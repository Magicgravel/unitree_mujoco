import mujoco
import yaml
from mujoco_lidar import MjLidarWrapper, scan_gen
import numpy as np
from pathlib import Path

from unitree_sdk2py.core.channel import ChannelPublisher
from unitree_sdk2py.utils.thread import RecurrentThread
# from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_, PointField_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_.PointField_Constants import FLOAT32_
from unitree_sdk2py.idl.default import sensor_msgs_msg_dds__PointField_Constants_PointCloud2_
from unitree_sdk2py.idl.default import sensor_msgs_msg_dds__PointField_Constants_PointField_


def _mat_to_quat(R):
    """3x3 旋转矩阵 -> 单位四元数 [w, x, y, z]."""
    q = np.empty(4)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        q[0] = 0.25 * s
        q[1] = (R[2, 1] - R[1, 2]) / s
        q[2] = (R[0, 2] - R[2, 0]) / s
        q[3] = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q[0] = (R[2, 1] - R[1, 2]) / s
        q[1] = 0.25 * s
        q[2] = (R[0, 1] + R[1, 0]) / s
        q[3] = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q[0] = (R[0, 2] - R[2, 0]) / s
        q[1] = (R[0, 1] + R[1, 0]) / s
        q[2] = 0.25 * s
        q[3] = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q[0] = (R[1, 0] - R[0, 1]) / s
        q[1] = (R[0, 2] + R[2, 0]) / s
        q[2] = (R[1, 2] + R[2, 1]) / s
        q[3] = 0.25 * s
    q /= np.linalg.norm(q)
    return q


def _slerp(q0, q1, t):
    """q0/q1: (4,) 单位四元数, t: (N,) -> (4, N)."""
    q0 = np.asarray(q0, dtype=np.float64).reshape(4, 1)
    q1 = np.asarray(q1, dtype=np.float64).reshape(4, 1)
    t = np.asarray(t, dtype=np.float64).reshape(1, -1)
    dot = float(q0[:, 0] @ q1[:, 0])
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        q = q0 + t * (q1 - q0)
    else:
        theta0 = np.arccos(np.clip(dot, -1.0, 1.0))
        sin_theta0 = np.sin(theta0)
        q = (np.sin((1.0 - t) * theta0) / sin_theta0) * q0 + (
            np.sin(t * theta0) / sin_theta0
        ) * q1
    return q / np.linalg.norm(q, axis=0)


def _quat_to_mat(q):
    """q: (4, N) [w, x, y, z] -> (3, 3, N) 旋转矩阵."""
    w, x, y, z = q[0], q[1], q[2], q[3]
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    R = np.empty((3, 3, q.shape[1]))
    R[0, 0] = 1.0 - 2.0 * (yy + zz)
    R[0, 1] = 2.0 * (xy - wz)
    R[0, 2] = 2.0 * (xz + wy)
    R[1, 0] = 2.0 * (xy + wz)
    R[1, 1] = 1.0 - 2.0 * (xx + zz)
    R[1, 2] = 2.0 * (yz - wx)
    R[2, 0] = 2.0 * (xz - wy)
    R[2, 1] = 2.0 * (yz + wx)
    R[2, 2] = 1.0 - 2.0 * (xx + yy)
    return R


class UnitreeLidar:
    def __init__(self, mj_model, mj_data, lidar: str, locker=None):
        self.mj_model = mj_model
        self.mj_data = mj_data
        # 与仿真线程共用的锁: mj_data 不是线程安全的, 射线追踪必须与 mj_step/viewer.sync 互斥
        self.locker = locker

        config_dir = Path(__file__).resolve().parent
        with open(config_dir / "lidar_config.yaml", "r") as f:
            config = yaml.safe_load(f)
        try:
            self.config = config[lidar]
        except KeyError:
            raise ValueError(f"LiDAR configuration for '{lidar}' not found in lidar_config.yaml")

        self.site_name = self.config.get("lidar_site", "mid360_link")
        site_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SITE, self.site_name)
        if site_id < 0:
            # <attach model="..." prefix="..."/> 组合子模型时名字带前缀, 如 "go2/lidar"
            suffix = "/" + self.site_name
            for i in range(mj_model.nsite):
                name = mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_SITE, i)
                if name and name.endswith(suffix):
                    site_id, self.site_name = i, name
                    break
        if site_id < 0:
            raise ValueError(f"LiDAR site '{self.site_name}' not found in the MJCF model")
        # 排除雷达所在的刚体, 否则射线会立即打在机器人自身(头部/躯干)网格上
        self.body_id = int(mj_model.site_bodyid[site_id])
        self.site_id = site_id

        self.cutoff_dist = float(self.config.get("cutoff_dist", 50.0))
        self.mj_lidar_wrapper = MjLidarWrapper(
            mj_model,
            site_name=self.site_name,
            backend="cpu",                      # 可选 "taichi", "jax", "warp"
            cutoff_dist=self.cutoff_dist,       # 最大探测距离
            args={"bodyexclude": self.body_id},
        )
        
        # 射线追踪用的私有 mjData 快照: mj_multiRay 要 5~20 ms, 不能占着锁做, 否则物理/渲染线程会被卡住
        self.mj_data_snapshot = mujoco.MjData(mj_model) if locker is not None else None

        if lidar == "mid360":
            self.livox_generator = scan_gen.LivoxGenerator("mid360")
            self.rays_theta, self.rays_phi = self.livox_generator.sample_ray_angles()
        elif lidar in ("l2", "l2_deskewed"):
            self.rays_theta, self.rays_phi = scan_gen.generate_airy96()
        else:
            raise ValueError(f"Unsupported LiDAR type '{lidar}'")

        self.deskew = bool(self.config.get("deskew", False))
        self.last_pose = None  # 上一帧 lidar site 的 (R, p), 用于运动畸变校正

        self.topic_points = self.config.get("topic_points", "")
        self.points_frequency = self.config.get("points_frequency", 10.0)
        self.frame_id = self.config.get("frame_id", "lidar_link")
        
        self.publisher = ChannelPublisher(self.topic_points, PointCloud2_)
        self.publisher.Init()
        self.points_thread = RecurrentThread(
            interval=1.0 / self.points_frequency,
            target=self.publish_points,
            name="points_thread",
        )
        self.points_thread.Start()
        
        print(f"LiDAR '{lidar}' initialized with topic '{self.topic_points}'")

    def publish_points(self):
        if self.mj_data is None:
            return

        # 锁内只拷贝状态快照(约 0.05 ms), 射线追踪放到锁外, 避免长时间阻塞 mj_step / viewer.sync
        if self.locker is not None:
            with self.locker:
                mujoco.mj_copyData(self.mj_data_snapshot, self.mj_model, self.mj_data)
            data = self.mj_data_snapshot
        else:
            data = self.mj_data

        ranges = self.mj_lidar_wrapper.trace_rays(
            data, self.rays_theta, self.rays_phi
        )
        stamp = float(data.time)

        # 转换为点云: 未命中时距离为 -1, 需要过滤
        valid = (ranges > 0.0) & (ranges < self.cutoff_dist)
        r = ranges[valid]
        theta = self.rays_theta[valid]
        phi = self.rays_phi[valid]
        # 雷达本体坐标系的点: theta=方位角(水平), phi=俯仰角(垂直)
        points = np.stack(
            (
                r * np.cos(phi) * np.cos(theta),
                r * np.cos(phi) * np.sin(theta),
                r * np.sin(phi),
            ),
            axis=1,
        ).astype(np.float32)

        if self.deskew:
            points = self._deskew_points(data, points, theta)
            # 运动畸变校正后, 过滤机身所处矩形区域的点云
            points = self._filter_body_points(data, points)

        # 构造并发布 PointCloud2
        msg = self.create_pointcloud2(points, stamp)
        self.publisher.Write(msg)

    def _deskew_points(self, data, local_points, theta):
        """按方位角把每条射线映射到扫描周期内的时刻, 用起止位姿插值, 变换到 odom(世界)坐标系."""
        R_end = data.site_xmat[self.site_id].reshape(3, 3)
        p_end = data.site_xpos[self.site_id]
        if self.last_pose is None:
            R_start, p_start = R_end.copy(), p_end.copy()
        else:
            R_start, p_start = self.last_pose
        self.last_pose = (R_end.copy(), p_end.copy())

        # 方位角 -180°..180° 线性映射到扫描周期内的时刻 [0, 1]
        frac = np.clip((theta + np.pi) / (2.0 * np.pi), 0.0, 1.0)

        q0 = _mat_to_quat(R_start)
        q1 = _mat_to_quat(R_end)
        R = _quat_to_mat(_slerp(q0, q1, frac))  # (3, 3, N)

        pos = p_start[None, :] + frac[:, None] * (p_end - p_start)[None, :]
        world = np.einsum("ijn,nj->ni", R, local_points) + pos
        return world.astype(np.float32)

    def _body_half_extents(self):
        """返回机身(base)局部坐标系下的半长宽高 [x, y, z] (米).

        优先读取 lidar_config.yaml 中 body_filter.half_extents;
        否则根据机身自身参与碰撞的几何体估计包围盒, 并加上 body_filter.margin.
        """
        cfg = self.config.get("body_filter") or {}
        half = cfg.get("half_extents")
        if half is not None:
            return np.asarray(half, dtype=np.float64)

        margin = float(cfg.get("margin", 0.05))
        model = self.mj_model
        lo = np.full(3, np.inf)
        hi = np.full(3, -np.inf)
        for g in range(model.ngeom):
            if model.geom_bodyid[g] != self.body_id:
                continue
            # 忽略纯可视化几何体, 只统计参与碰撞的包围体
            if model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
                continue
            pos = model.geom_pos[g].copy()
            size = model.geom_size[g]
            gtype = model.geom_type[g]
            if gtype == mujoco.mjtGeom.mjGEOM_BOX:
                h = size[:3].copy()
            elif gtype == mujoco.mjtGeom.mjGEOM_CYLINDER:
                h = np.array([size[0], size[0], size[1]])
            elif gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
                h = np.array([size[0], size[0], size[0]])
            elif gtype == mujoco.mjtGeom.mjGEOM_CAPSULE:
                h = np.array([size[0], size[0], size[0] + size[1]])
            else:
                continue
            lo = np.minimum(lo, pos - h)
            hi = np.maximum(hi, pos + h)
        if np.isinf(lo).any():
            # 兜底默认值: 0.5 m x 0.3 m x 0.4 m
            half = np.array([0.5, 0.3, 0.4])
        else:
            half = (hi - lo) / 2.0
        return half + margin

    def _filter_body_points(self, data, points):
        """剔除机身(base)矩形包围盒内的点云.

        points: (N, 3) 世界(odom)坐标系. 将点变换到机身局部坐标系,
        过滤落在机身半长宽高范围内的点, 用于去除打在自身躯干/腿上的杂点.
        """
        if points.shape[0] == 0:
            return points
        R = data.xmat[self.body_id].reshape(3, 3)  # 机身 -> 世界
        p = data.xpos[self.body_id]                # 机身原点 (世界系)
        # R 为正交阵, 世界系向量左乘 R^T 等价于右乘 R
        local = (points.astype(np.float64) - p) @ R
        half = self._body_half_extents()
        inside = (
            (np.abs(local[:, 0]) <= half[0])
            & (np.abs(local[:, 1]) <= half[1])
            & (np.abs(local[:, 2]) <= half[2])
        )
        return points[~inside]

    def create_pointcloud2(self, points: np.ndarray, stamp: float = 0.0):
        msg = sensor_msgs_msg_dds__PointField_Constants_PointCloud2_()
        # stamp 必须是 builtin_interfaces/Time (sec, nanosec), 不能直接赋 int
        sec = int(stamp)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = int(round((stamp - sec) * 1e9)) % 1000000000
        msg.header.frame_id = self.frame_id
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField_(name="x", offset=0, datatype=FLOAT32_, count=1),
            PointField_(name="y", offset=4, datatype=FLOAT32_, count=1),
            PointField_(name="z", offset=8, datatype=FLOAT32_, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * len(points)
        msg.is_dense = True
        msg.data = points.tobytes()
        return msg