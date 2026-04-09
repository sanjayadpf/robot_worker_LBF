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


def create_ros2_graph():
    articulation_prim = "/World/Robot/base_link"
    chassis_prim = "/World/Robot/base_link"

    # ------------------------------------------------------------------
    # CHANGE THESE PATHS TO MATCH THE CAMERA AND LIDAR PRIMS IN YOUR USD
    # ------------------------------------------------------------------
    camera_prim = "/World/Robot/base_link/camera"
    lidar_prim = "/World/Robot/base_link/lidar"

    og.Controller.edit(
        {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                # Core execution / time / context
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),

                # Existing publishers
                ("ClockPub", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("JointStatePub", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("TFPub", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("ComputeOdom", "isaacsim.core.nodes.IsaacComputeOdometry"),
                ("OdomPub", "isaacsim.ros2.bridge.ROS2PublishOdometry"),

                # Camera pipeline
                ("CameraRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("CameraHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"),

                # LiDAR pipeline
                ("LidarRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                ("LidarHelper", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
            ],
            og.Controller.Keys.CONNECT: [
                # ----------------------------------------------------------
                # Existing graph connections
                # ----------------------------------------------------------
                ("OnPlaybackTick.outputs:tick", "ClockPub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "JointStatePub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "TFPub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ComputeOdom.inputs:execIn"),

                ("ComputeOdom.outputs:execOut", "OdomPub.inputs:execIn"),

                ("Context.outputs:context", "ClockPub.inputs:context"),
                ("Context.outputs:context", "JointStatePub.inputs:context"),
                ("Context.outputs:context", "TFPub.inputs:context"),
                ("Context.outputs:context", "OdomPub.inputs:context"),

                ("ReadSimTime.outputs:simulationTime", "ClockPub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "JointStatePub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "TFPub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "OdomPub.inputs:timeStamp"),

                ("ComputeOdom.outputs:position", "OdomPub.inputs:position"),
                ("ComputeOdom.outputs:orientation", "OdomPub.inputs:orientation"),
                ("ComputeOdom.outputs:linearVelocity", "OdomPub.inputs:linearVelocity"),
                ("ComputeOdom.outputs:angularVelocity", "OdomPub.inputs:angularVelocity"),

                # ----------------------------------------------------------
                # Camera connections
                # OnPlaybackTick -> Create Render Product -> Camera Helper
                # ----------------------------------------------------------
                ("OnPlaybackTick.outputs:tick", "CameraRenderProduct.inputs:execIn"),
                ("CameraRenderProduct.outputs:execOut", "CameraHelper.inputs:execIn"),
                ("CameraRenderProduct.outputs:renderProductPath", "CameraHelper.inputs:renderProductPath"),
                ("Context.outputs:context", "CameraHelper.inputs:context"),

                # ----------------------------------------------------------
                # LiDAR connections
                # OnPlaybackTick -> Create Render Product -> Lidar Helper
                # ----------------------------------------------------------
                ("OnPlaybackTick.outputs:tick", "LidarRenderProduct.inputs:execIn"),
                ("LidarRenderProduct.outputs:execOut", "LidarHelper.inputs:execIn"),
                ("LidarRenderProduct.outputs:renderProductPath", "LidarHelper.inputs:renderProductPath"),
                ("Context.outputs:context", "LidarHelper.inputs:context"),
            ],
            og.Controller.Keys.SET_VALUES: [
                # ----------------------------------------------------------
                # Existing publisher settings
                # ----------------------------------------------------------
                ("ClockPub.inputs:topicName", "/clock"),
                ("JointStatePub.inputs:topicName", "/joint_states"),
                ("TFPub.inputs:topicName", "/tf"),
                ("OdomPub.inputs:topicName", "/odom"),
                ("OdomPub.inputs:odomFrameId", "odom"),
                ("OdomPub.inputs:chassisFrameId", "base_link"),

                ("JointStatePub.inputs:targetPrim", [articulation_prim]),
                ("TFPub.inputs:targetPrims", [articulation_prim]),
                ("ComputeOdom.inputs:chassisPrim", [chassis_prim]),

                # ----------------------------------------------------------
                # Camera settings
                # Isaac Create Render Product expects cameraPrim and outputs
                # renderProductPath, which ROS2CameraHelper consumes.
                # ----------------------------------------------------------
                ("CameraRenderProduct.inputs:cameraPrim", [camera_prim]),
                ("CameraRenderProduct.inputs:width", 640),
                ("CameraRenderProduct.inputs:height", 480),

                ("CameraHelper.inputs:topicName", "/camera/image_raw"),
                ("CameraHelper.inputs:type", "rgb"),
                ("CameraHelper.inputs:frameId", "camera_link"),

                # ----------------------------------------------------------
                # LiDAR settings
                # ROS2RtxLidarHelper supports type=laser_scan and topic /scan
                # ----------------------------------------------------------
                ("LidarRenderProduct.inputs:cameraPrim", [lidar_prim]),

                ("LidarHelper.inputs:topicName", "/scan"),
                ("LidarHelper.inputs:type", "laser_scan"),
                ("LidarHelper.inputs:frameId", "lidar_link"),
            ],
        },
    )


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

    create_prim("/World/Robot", "Xform")
    add_reference_to_stage(robot_usd, "/World/Robot")

    robot_prim = omni.usd.get_context().get_stage().GetPrimAtPath("/World/Robot")
    xform = UsdGeom.Xformable(robot_prim)
    xform.ClearXformOpOrder()
    translate_op = xform.AddTranslateOp()
    translate_op.Set(Gf.Vec3d(0.0, 0.0, 0.0))

    create_ros2_graph()

    world.reset()
    print("Robot successfully loaded into Isaac Sim with ROS 2 graph.")
    print("Publishing:")
    print("  /clock")
    print("  /joint_states")
    print("  /tf")
    print("  /odom")
    print("  /camera/image_raw")
    print("  /scan")

    while simulation_app.is_running():
        world.step(render=True)

    simulation_app.close()


if __name__ == "__main__":
    main()