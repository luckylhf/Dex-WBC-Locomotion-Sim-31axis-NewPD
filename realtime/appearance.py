"""Render the Dex exterior meshes. MJCF geom group 1 contains its collision proxies."""
import mujoco


def robot_view_options(options=None):
    if options is None:
        options = mujoco.MjvOption()
    # Dex 模型把碰撞凸包和脚底胶囊放在组 1，机器人外观网格在组 2，地面和地形在组 0。
    # 这里只关闭组 1 的绘制。MuJoCo 仍使用这些碰撞体与地形计算接触力。
    options.geomgroup[1] = 0
    return options
