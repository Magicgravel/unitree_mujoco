import argparse
import time
import mujoco
import mujoco.viewer
from threading import Thread
import threading
import yaml
from pathlib import Path

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py_bridge import UnitreeSdk2Bridge, ElasticBand


NUM_MOTOR_IDL_GO = 20
NUM_MOTOR_IDL_HG = 35


class UnitreeMujoco:
    def __init__(self, config):
        self.config = config
        self.locker = threading.Lock()

        if self.config["scene"]:
            model_path = self.config["scene"]
        else:
            current_dir = Path(__file__).resolve().parent
            model_path = str(current_dir / f"unitree_robots/{self.config['robot']}/scene.xml")
        
        self.mj_model = mujoco.MjModel.from_xml_path(model_path)
        self.mj_data = mujoco.MjData(self.mj_model)
        self.idl_type = (self.mj_model.nu > NUM_MOTOR_IDL_GO) # 0: unitree_go, 1: unitree_hg

        if self.config["simulator"] == "mujoco":
            if self.config["enable_elastic_band"]:
                self.elastic_band = ElasticBand()
                if self.idl_type:
                    self.band_attached_link = self.mj_model.body("torso_link").id
                else:
                    self.band_attached_link = self.mj_model.body("base_link").id
                self.viewer = mujoco.viewer.launch_passive(
                    self.mj_model, self.mj_data, key_callback=self.elastic_band.MujuocoKeyCallback
                )
            else:
                self.viewer = mujoco.viewer.launch_passive(self.mj_model, self.mj_data)
        elif self.config["simulator"] == "mujoco-studio":
            from mujoco.studio import app as studio_app, launch_passive, viewer_protocol
            viewer_config = viewer_protocol.ViewerConfig(gfx='web', open_browser=True)
            self.viewer = launch_passive.launch(viewer_config, plugins=[studio_app.App()])
            self.viewer.set_model(self.mj_model, model_path, self.mj_data)
        
        if self.config["lidar"]:
            from unitree_lidar import UnitreeLidar
            self.unitree_lidar = UnitreeLidar(
                self.mj_model, self.mj_data, self.config["lidar"], locker=self.locker
            )

        self.mj_model.opt.timestep = self.config["simulate_dt"]

        time.sleep(0.2)

    def SimulationThread(self):
        self.unitree_bridge = UnitreeSdk2Bridge(self.mj_model, self.mj_data)

        if self.config["use_joystick"]:
            self.unitree_bridge.SetupJoystick(device_id=0, js_type=self.config["joystick_type"])
        if self.config["print_scene_information"]:
            self.unitree_bridge.PrintSceneInformation()

        while self.viewer.is_running():
            step_start = time.perf_counter()

            self.locker.acquire()

            if self.config["enable_elastic_band"]:
                if self.elastic_band.enable:
                    self.mj_data.xfrc_applied[self.band_attached_link, :3] = self.elastic_band.Advance(
                        self.mj_data.qpos[:3], self.mj_data.qvel[:3]
                    )
            mujoco.mj_step(self.mj_model, self.mj_data)

            self.locker.release()

            time_until_next_step = self.mj_model.opt.timestep - (
                time.perf_counter() - step_start
            )
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)

    def PhysicsViewerThread(self):
        while self.viewer.is_running():
            self.locker.acquire()
            self.viewer.sync()
            self.locker.release()
            time.sleep(self.config["viewer_dt"])

    def start_simulation(self):
        self.viewer_thread = Thread(target=self.PhysicsViewerThread)
        self.sim_thread = Thread(target=self.SimulationThread)
        self.viewer_thread.start()
        self.sim_thread.start()
    
    def stop_simulation(self):
        # 关闭渲染窗口, 让 viewer/sim 线程退出
        viewer = getattr(self, "viewer", None)
        if viewer is not None and viewer.is_running():
            viewer.close()
        if self.viewer_thread is not None and self.viewer_thread.is_alive():
            self.viewer_thread.join()
        if self.sim_thread is not None and self.sim_thread.is_alive():
            self.sim_thread.join()
    
    def reset(self):
        self.locker.acquire()
        mujoco.mj_resetData(self.mj_model, self.mj_data)
        self.locker.release()


if __name__ == "__main__":
    config_dir = Path(__file__).resolve().parent
    with open(config_dir / "config.yaml", "r") as f:
        config = yaml.safe_load(f)
    
    parser = argparse.ArgumentParser(
        description="Unitree Mujoco Simulation",
    )
    for config_key in config:
        parser.add_argument(f"--{config_key}", type=type(config[config_key]), default=config[config_key])
    args = parser.parse_args()
    for config_key in config:
        config[config_key] = getattr(args, config_key)
    
    ChannelFactoryInitialize(config["domain_id"], config["interface"])
    
    if config["simulator"] in ["mujoco", "mujoco-studio"]:
        unitree = UnitreeMujoco(config)
        unitree.start_simulation()
    # elif config["simulator"] == "mjswan":
    #     from unitree_mjswan import UnitreeMjswam
    #     unitree = UnitreeMjswam(config)
    #     unitree.start_simulation()