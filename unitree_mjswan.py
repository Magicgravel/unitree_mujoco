import mujoco
import yaml
import mjswan


class UnitreeMjswam:
    def __init__(self, config):
        # 1. 加载一个 MuJoCo 模型
        model_path = f"unitree_robots/{config['robot']}/{config['robot_scene']}"
        mjspec = mujoco.MjSpec.from_file(model_path)

        # 2. 构建应用
        self.builder = mjswan.Builder()
        # 添加一个项目，并在其中添加一个场景（传入模型）
        self.builder.add_project(name="Sanity Check").add_scene(name="Test Model", spec=mjspec)

    def start_simulation(self):
        # 3. 生成并启动（会在浏览器中打开）
        app = self.builder.build()
        app.launch()


if __name__ == "__main__":
    with open("config.yaml", "r") as f:
        config = yaml.safe_load(f)
    
    unitree = UnitreeMjswam(config)
    unitree.start_simulation()