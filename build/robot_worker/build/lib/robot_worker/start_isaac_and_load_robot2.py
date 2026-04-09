#!/usr/bin/env python3
import math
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
from pxr import UsdGeom, Gf, Sdf


def add_mecanum_metadata():
    """
    Add mecanum/omni wheel metadata required by HolonomicRobotUsdSetup.
    Replace these wheel joint prim paths and values with your actual wheel joint paths.
    """
    stage = omni.usd.get_context().get_stage()

    # TODO: replace with your real wheel joint prim paths
    wheel_joint_paths = [
        "/World/Robot/front_left_wheel_joint",
        "/World/Robot/front_right_wheel_joint",
        "/World/Robot/rear_left_wheel_joint",
        "/World/Robot/rear_right_wheel_joint",
    ]
    # TODO: replace with your actual wheel radius in meters
    wheel_radius = 0.05

    # TODO: replace with the correct mecanum/omni roller angles for your robot
    # Common mecanum setups often use +/-45 degrees, but verify your robot.
    mecanum_angles_deg = [math.radians(45.0), math.radians(-45.0), math.radians(-45.0), math.radians(45.0)]
    

    for path, angle in zip(wheel_joint_paths, mecanum_angles_deg):
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            carb.log_warn(f"Wheel joint prim not found: {path}")
            continue

        prim.CreateAttribute("isaacmecanumwheel:radius", Sdf.ValueTypeNames.Float).Set(wheel_radius)
        prim.CreateAttribute("isaacmecanumwheel:angle", Sdf.ValueTypeNames.Float).Set(angle)


def create_ros2_graph():
    articulation_prim = "/World/Robot/base_link"
    chassis_prim = "/World/Robot/base_link"
    com_prim = "/World/Robot/base_link"

    og.Controller.edit(
        {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),

                # State publishers
                ("ClockPub", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("JointStatePub", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                ("TFPub", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("ComputeOdom", "isaacsim.core.nodes.IsaacComputeOdometry"),
                ("OdomPub", "isaacsim.ros2.bridge.ROS2PublishOdometry"),

                # Holonomic control chain
                ("CmdVelSub", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                ("HolonomicSetup", "isaacsim.robot.wheeled_robots.HolonomicRobotUsdSetup"),
                ("HolonomicController", "isaacsim.robot.wheeled_robots.HolonomicController"),
                ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ],
            og.Controller.Keys.CONNECT: [
                # Publishers tick every frame
                ("OnPlaybackTick.outputs:tick", "ClockPub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "JointStatePub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "TFPub.inputs:execIn"),
                ("OnPlaybackTick.outputs:tick", "ComputeOdom.inputs:execIn"),

                ("ComputeOdom.outputs:execOut", "OdomPub.inputs:execIn"),

                ("Context.outputs:context", "ClockPub.inputs:context"),
                ("Context.outputs:context", "JointStatePub.inputs:context"),
                ("Context.outputs:context", "TFPub.inputs:context"),
                ("Context.outputs:context", "OdomPub.inputs:context"),
                ("Context.outputs:context", "CmdVelSub.inputs:context"),

                ("ReadSimTime.outputs:simulationTime", "ClockPub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "JointStatePub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "TFPub.inputs:timeStamp"),
                ("ReadSimTime.outputs:simulationTime", "OdomPub.inputs:timeStamp"),

                ("ComputeOdom.outputs:position", "OdomPub.inputs:position"),
                ("ComputeOdom.outputs:orientation", "OdomPub.inputs:orientation"),
                ("ComputeOdom.outputs:linearVelocity", "OdomPub.inputs:linearVelocity"),
                ("ComputeOdom.outputs:angularVelocity", "OdomPub.inputs:angularVelocity"),

                # /cmd_vel subscriber:
                # execOut fires when a new Twist arrives
                ("CmdVelSub.outputs:execOut", "HolonomicController.inputs:execIn"),
                ("CmdVelSub.outputs:execOut", "ArticulationController.inputs:execIn"),

                # This version uses linearVelocity directly.
                # So linear.x -> x and linear.y -> y work.
                # angular.z is not packed in yet.
                ("CmdVelSub.outputs:linearVelocity", "HolonomicController.inputs:inputVelocity"),

                # USD setup feeds wheel geometry + joint names into holonomic control
                ("HolonomicSetup.outputs:wheelRadius", "HolonomicController.inputs:wheelRadius"),
                ("HolonomicSetup.outputs:wheelPositions", "HolonomicController.inputs:wheelPositions"),
                ("HolonomicSetup.outputs:wheelOrientations", "HolonomicController.inputs:wheelOrientations"),
                ("HolonomicSetup.outputs:mecanumAngles", "HolonomicController.inputs:mecanumAngles"),
                ("HolonomicSetup.outputs:wheelAxis", "HolonomicController.inputs:wheelAxis"),
                ("HolonomicSetup.outputs:upAxis", "HolonomicController.inputs:upAxis"),

                ("HolonomicController.outputs:jointVelocityCommand",
                 "ArticulationController.inputs:velocityCommand"),
                ("HolonomicSetup.outputs:wheelDofNames",
                 "ArticulationController.inputs:jointNames"),
            ],
            og.Controller.Keys.SET_VALUES: [
                # ROS topic names
                ("ClockPub.inputs:topicName", "/clock"),
                ("JointStatePub.inputs:topicName", "/joint_states"),
                ("TFPub.inputs:topicName", "/tf"),
                ("OdomPub.inputs:topicName", "/odom"),
                ("OdomPub.inputs:odomFrameId", "odom"),
                ("OdomPub.inputs:chassisFrameId", "base_link"),

                # Existing state publisher targets
                ("JointStatePub.inputs:targetPrim", [articulation_prim]),
                ("TFPub.inputs:targetPrims", [articulation_prim]),
                ("ComputeOdom.inputs:chassisPrim", [chassis_prim]),

                # /cmd_vel subscriber
                ("CmdVelSub.inputs:topicName", "/cmd_vel"),
                ("CmdVelSub.inputs:queueSize", 10),

                # Holonomic robot setup
                ("HolonomicSetup.inputs:usePath", True),
                ("HolonomicSetup.inputs:robotPrimPath", articulation_prim),
                ("HolonomicSetup.inputs:comPrimPath", com_prim),

                # Holonomic controller limits/tuning
                ("HolonomicController.inputs:maxLinearSpeed", 1.5),
                ("HolonomicController.inputs:maxAngularSpeed", 1.5),
                ("HolonomicController.inputs:maxWheelSpeed", 20.0),
                ("HolonomicController.inputs:linearGain", 1.0),
                ("HolonomicController.inputs:angularGain", 1.0),

                # Articulation controller target
                ("ArticulationController.inputs:robotPath", articulation_prim),
                
            ],
        },
    )


def main():
    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.robot.wheeled_robots")
    enable_extension("isaacsim.core.nodes")

    script_dir = os.path.dirname(os.path.abspath(__file__))
    package_root = os.path.dirname(script_dir)

    robot_filename = "redo3_in_stage.usd"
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

    # Add wheel metadata before building the graph
    add_mecanum_metadata()

    create_ros2_graph()

    world.reset()
    print("Robot successfully loaded into Isaac Sim with ROS 2 graph and holonomic controller.")

    while simulation_app.is_running():
        world.step(render=True)

    simulation_app.close()


if __name__ == "__main__":
    main()