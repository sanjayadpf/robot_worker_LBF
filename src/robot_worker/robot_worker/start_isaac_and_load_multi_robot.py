#!/usr/bin/env python3
import os
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import omni
import carb

from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import UsdGeom, Gf, Sdf


def set_robot_pose(stage, prim_path, xyz):
    """Set the world translation of the robot root prim."""
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        carb.log_error(f"Invalid prim path: {prim_path}")
        return

    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    translate_op = xform.AddTranslateOp()
    translate_op.Set(Gf.Vec3d(*xyz))


def add_namespace_attr(prim, namespace):
    """
    Add Isaac namespace attribute to a prim.
    This helps auto-generate ROS namespaces for supported ROS2 helper nodes.
    """
    attr = prim.GetAttribute("isaac:namespace")
    if not attr.IsValid():
        attr = prim.CreateAttribute("isaac:namespace", Sdf.ValueTypeNames.String)
    attr.Set(namespace)


def apply_namespace_to_ros_nodes(stage, root_path, namespace):
    """
    Recursively walk all prims under root_path and set ROS OmniGraph node namespace
    if the prim has an 'inputs:nodeNamespace' attribute.
    """
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        carb.log_error(f"Root prim not found: {root_path}")
        return

    stack = [root_prim]
    while stack:
        prim = stack.pop()

        # Set automatic namespace on every prim if you want the auto-namespace workflow
        # to have enough information in the hierarchy.
        add_namespace_attr(prim, namespace)

        # If this prim is a ROS OmniGraph node with inputs:nodeNamespace, set it
        ns_attr = prim.GetAttribute("inputs:nodeNamespace")
        if ns_attr.IsValid():
            ns_attr.Set(namespace)
            carb.log_info(f"Set namespace on {prim.GetPath()} -> {namespace}")

        # Optional: some graphs may use frame ids you also want to prefix manually
        # Uncomment and adapt if your graph exposes these attributes.
        #
        # frame_attr = prim.GetAttribute("inputs:frameId")
        # if frame_attr.IsValid():
        #     old_frame = frame_attr.Get()
        #     if old_frame and not str(old_frame).startswith(namespace + "/"):
        #         frame_attr.Set(f"{namespace}/{old_frame}")

        for child in prim.GetChildren():
            stack.append(child)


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

    stage = omni.usd.get_context().get_stage()

    # Three robot instances and their spawn locations
    robots = [
        {"name": "robot0", "prim_path": "/World/robot0", "pos": (0.0, 0.0, 0.0)},
        {"name": "robot1", "prim_path": "/World/robot1", "pos": (2.0, 0.0, 0.0)},
        {"name": "robot2", "prim_path": "/World/robot2", "pos": (0.0, 2.0, 0.0)},
    ]

    # Load the same robot USD three times
    for robot in robots:
        add_reference_to_stage(robot_usd, robot["prim_path"])
        set_robot_pose(stage, robot["prim_path"], robot["pos"])

        # Apply namespace settings to root + ROS graph nodes inside that robot
        apply_namespace_to_ros_nodes(stage, robot["prim_path"], robot["name"])

    world.reset()
    print("Loaded 3 robots with namespaces: robot0, robot1, robot2")

    while simulation_app.is_running():
        world.step(render=True)

    simulation_app.close()


if __name__ == "__main__":
    main()