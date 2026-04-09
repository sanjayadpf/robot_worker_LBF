#!/usr/bin/env python3
import os
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import omni
import carb
import omni.graph.core as og

from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.prims import create_prim
from pxr import UsdGeom, Gf


def main():
    enable_extension("isaacsim.ros2.bridge")

    script_dir = os.path.dirname(os.path.abspath(__file__))
    package_root = os.path.dirname(script_dir)

    robot_filename = "new_completed_bot.usd"
    robot_usd = os.path.join(package_root, "usd", robot_filename)

    if not os.path.exists(robot_usd):
        carb.log_error(f"Robot USD not found: {robot_usd}")
        simulation_app.close()
        return

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()

    #create_prim("/World/Robot", "Xform")
    add_reference_to_stage(robot_usd, "/World/Robot")

    robot_prim = omni.usd.get_context().get_stage().GetPrimAtPath("/World/Robot")
    xform = UsdGeom.Xformable(robot_prim)
    xform.ClearXformOpOrder()
    translate_op = xform.AddTranslateOp()
    translate_op.Set(Gf.Vec3d(0.0, 0.0, 0.0))

   

    world.reset()
    print("Robot successfully loaded into Isaac Sim with ROS 2 graph.")

    while simulation_app.is_running():
        world.step(render=True)

    simulation_app.close()


if __name__ == "__main__":
    main()