#!/usr/bin/env python3
import os
import math
import random
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import omni
import carb

from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage

from pxr import (
    UsdGeom,
    Gf,
    Sdf,
    UsdLux,
    UsdShade,
    UsdPhysics,
    PhysxSchema,
)


# =========================================================
# Config
# =========================================================
GRID_SIZE = 10
CELL_SIZE = 1.0
GRID_ORIGIN_X = -4.5
GRID_ORIGIN_Y = -4.5

ROBOT_Z = 0.0

WALL_HEIGHT = 1.0
WALL_THICKNESS = 0.2
ARENA_SIZE = 10.0

NUM_OBSTACLES = 10
NUM_FOOD = 4

# For repeatable random placement set an integer here
RANDOM_SEED = None
# RANDOM_SEED = 42

# ---------------------------------------------------------
# Footprint radii used for overlap checking in XY plane
# ---------------------------------------------------------
# Robot safety radius: adjust if your robot is larger/smaller
ROBOT_RADIUS = 0.60

# 1x1 cube obstacle -> half diagonal = sqrt(0.5^2 + 0.5^2)
OBSTACLE_RADIUS = math.sqrt(0.5**2 + 0.5**2)   # ~0.707

# food cylinder radius
FOOD_RADIUS = 0.20

# extra clearance margin between all objects
CLEARANCE = 0.10


# =========================================================
# Geometry helpers
# =========================================================
def xy_distance(p1, p2):
    return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)


def grid_to_world(cell_x, cell_y, z=0.0):
    x = GRID_ORIGIN_X + cell_x * CELL_SIZE
    y = GRID_ORIGIN_Y + cell_y * CELL_SIZE
    return (x, y, z)


def ensure_translate_rotate_scale_ops(xformable):
    translate_op = None
    rotate_op = None
    scale_op = None

    for op in xformable.GetOrderedXformOps():
        op_type = op.GetOpType()
        if op_type == UsdGeom.XformOp.TypeTranslate:
            translate_op = op
        elif op_type == UsdGeom.XformOp.TypeRotateXYZ:
            rotate_op = op
        elif op_type == UsdGeom.XformOp.TypeScale:
            scale_op = op

    if translate_op is None:
        translate_op = xformable.AddTranslateOp()
    if rotate_op is None:
        rotate_op = xformable.AddRotateXYZOp()
    if scale_op is None:
        scale_op = xformable.AddScaleOp()

    return translate_op, rotate_op, scale_op


def set_pose(stage, prim_path, position, yaw_deg=0.0, scale=(1.0, 1.0, 1.0)):
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        carb.log_error(f"Invalid prim path: {prim_path}")
        return False

    xform = UsdGeom.Xformable(prim)
    translate_op, rotate_op, scale_op = ensure_translate_rotate_scale_ops(xform)

    translate_op.Set(Gf.Vec3d(*position))
    rotate_op.Set(Gf.Vec3f(0.0, 0.0, yaw_deg))
    scale_op.Set(Gf.Vec3f(*scale))
    return True


# =========================================================
# ROS namespace helpers
# =========================================================
def add_namespace_attr(prim, namespace):
    attr = prim.GetAttribute("isaac:namespace")
    if not attr.IsValid():
        attr = prim.CreateAttribute("isaac:namespace", Sdf.ValueTypeNames.String)
    attr.Set(namespace)


def apply_namespace_to_ros_nodes(stage, root_path, namespace):
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        carb.log_error(f"Root prim not found: {root_path}")
        return

    stack = [root_prim]
    while stack:
        prim = stack.pop()

        add_namespace_attr(prim, namespace)

        ns_attr = prim.GetAttribute("inputs:nodeNamespace")
        if ns_attr.IsValid():
            ns_attr.Set(namespace)

        for child in prim.GetChildren():
            stack.append(child)


# =========================================================
# Materials
# =========================================================
def create_preview_material(stage, material_path, color_rgb):
    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, material_path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color_rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.4)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)

    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def bind_material(prim, material):
    UsdShade.MaterialBindingAPI(prim).Bind(material)


# =========================================================
# Primitive creation
# =========================================================
def make_static_cuboid(stage, prim_path, position, size_xyz, color_rgb):
    UsdGeom.Xform.Define(stage, prim_path)
    set_pose(stage, prim_path, position, yaw_deg=0.0, scale=size_xyz)

    cube = UsdGeom.Cube.Define(stage, prim_path + "/geom")
    cube.CreateSizeAttr(1.0)

    cube_prim = stage.GetPrimAtPath(prim_path + "/geom")
    UsdPhysics.CollisionAPI.Apply(cube_prim)
    PhysxSchema.PhysxCollisionAPI.Apply(cube_prim)

    material = create_preview_material(stage, prim_path + "/Looks/Mat", color_rgb)
    bind_material(cube_prim, material)


def make_static_cylinder(stage, prim_path, position, radius, height, color_rgb):
    UsdGeom.Xform.Define(stage, prim_path)
    set_pose(stage, prim_path, position, yaw_deg=0.0, scale=(1.0, 1.0, 1.0))

    cyl = UsdGeom.Cylinder.Define(stage, prim_path + "/geom")
    cyl.CreateRadiusAttr(radius)
    cyl.CreateHeightAttr(height)
    cyl.CreateAxisAttr("Z")

    cyl_prim = stage.GetPrimAtPath(prim_path + "/geom")
    UsdPhysics.CollisionAPI.Apply(cyl_prim)
    PhysxSchema.PhysxCollisionAPI.Apply(cyl_prim)

    material = create_preview_material(stage, prim_path + "/Looks/Mat", color_rgb)
    bind_material(cyl_prim, material)


# =========================================================
# Scene builders
# =========================================================
def add_scene_light(stage):
    light = UsdLux.DistantLight.Define(stage, "/World/DistantLight")
    light.CreateIntensityAttr(5000)


def load_robot(stage, usd_path, prim_path, position, yaw_deg=0.0):
    if not os.path.exists(usd_path):
        carb.log_error(f"Robot USD not found: {usd_path}")
        return False

    add_reference_to_stage(usd_path, prim_path)
    ok = set_pose(stage, prim_path, position, yaw_deg=yaw_deg, scale=(1.0, 1.0, 1.0))
    return ok


def build_square_walls(stage):
    hz = WALL_HEIGHT / 2.0

    make_static_cuboid(
        stage,
        "/World/wall_north",
        position=(0.0, 5.0, hz),
        size_xyz=(ARENA_SIZE + WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT),
        color_rgb=(0.8, 0.8, 0.8),
    )
    make_static_cuboid(
        stage,
        "/World/wall_south",
        position=(0.0, -5.0, hz),
        size_xyz=(ARENA_SIZE + WALL_THICKNESS, WALL_THICKNESS, WALL_HEIGHT),
        color_rgb=(0.8, 0.8, 0.8),
    )
    make_static_cuboid(
        stage,
        "/World/wall_east",
        position=(5.0, 0.0, hz),
        size_xyz=(WALL_THICKNESS, ARENA_SIZE + WALL_THICKNESS, WALL_HEIGHT),
        color_rgb=(0.8, 0.8, 0.8),
    )
    make_static_cuboid(
        stage,
        "/World/wall_west",
        position=(-5.0, 0.0, hz),
        size_xyz=(WALL_THICKNESS, ARENA_SIZE + WALL_THICKNESS, WALL_HEIGHT),
        color_rgb=(0.8, 0.8, 0.8),
    )


def create_obstacle(stage, prim_path, position):
    make_static_cuboid(
        stage,
        prim_path,
        position=position,
        size_xyz=(1.0, 1.0, 1.0),
        color_rgb=(0.2, 0.2, 0.2),
    )


def create_food(stage, prim_path, position, level):
    color = (0.0, 0.0, 1.0) if level == 1 else (1.0, 0.0, 0.0)
    make_static_cylinder(
        stage,
        prim_path,
        position=position,
        radius=0.2,
        height=0.5,
        color_rgb=color,
    )


# =========================================================
# Placement helpers
# =========================================================
def is_position_free(candidate_xy, candidate_radius, occupied_objects):
    for obj in occupied_objects:
        min_dist = candidate_radius + obj["radius"] + CLEARANCE
        if xy_distance(candidate_xy, obj["xy"]) < min_dist:
            return False
    return True


def generate_non_overlapping_positions(num_positions, radius, occupied_objects, rng, max_tries=5000):
    all_cells = [(i, j) for i in range(GRID_SIZE) for j in range(GRID_SIZE)]
    rng.shuffle(all_cells)

    selected = []

    for cell in all_cells:
        wx, wy, _ = grid_to_world(cell[0], cell[1], 0.0)

        # keep objects a little inside the walls
        if abs(wx) > 4.0 or abs(wy) > 4.0:
            continue

        candidate_xy = (wx, wy)

        if is_position_free(candidate_xy, radius, occupied_objects):
            selected.append((cell, candidate_xy))
            occupied_objects.append({"xy": candidate_xy, "radius": radius})

            if len(selected) == num_positions:
                return selected

    raise RuntimeError(
        f"Could not find {num_positions} non-overlapping positions. "
        f"Try reducing counts or radii."
    )


# =========================================================
# Main
# =========================================================
def main():
    enable_extension("isaacsim.ros2.bridge")

    rng = random.Random()
    if RANDOM_SEED is not None:
        rng.seed(RANDOM_SEED)

    script_dir = os.path.dirname(os.path.abspath(__file__))
    package_root = os.path.dirname(script_dir)
    robot_usd = os.path.join(package_root, "usd", "new_completed_bot.usd")

    if not os.path.exists(robot_usd):
        carb.log_error(f"Robot USD not found: {robot_usd}")
        simulation_app.close()
        return

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()

    stage = omni.usd.get_context().get_stage()
    add_scene_light(stage)

    robots = [
        {"name": "robot0", "prim_path": "/World/robot0", "pos": (0.0, 0.0, ROBOT_Z), "yaw": 0.0},
        {"name": "robot1", "prim_path": "/World/robot1", "pos": (2.0, 0.0, ROBOT_Z), "yaw": 0.0},
        {"name": "robot2", "prim_path": "/World/robot2", "pos": (0.0, 2.0, ROBOT_Z), "yaw": 0.0},
    ]

    occupied_objects = []

    for robot in robots:
        ok = load_robot(
            stage=stage,
            usd_path=robot_usd,
            prim_path=robot["prim_path"],
            position=robot["pos"],
            yaw_deg=robot["yaw"],
        )
        if ok:
            apply_namespace_to_ros_nodes(stage, robot["prim_path"], robot["name"])
            occupied_objects.append(
                {
                    "xy": (robot["pos"][0], robot["pos"][1]),
                    "radius": ROBOT_RADIUS,
                }
            )

    build_square_walls(stage)

    obstacle_positions = generate_non_overlapping_positions(
        num_positions=NUM_OBSTACLES,
        radius=OBSTACLE_RADIUS,
        occupied_objects=occupied_objects,
        rng=rng,
    )

    for idx, (_, xy) in enumerate(obstacle_positions):
        create_obstacle(stage, f"/World/obstacle_{idx}", (xy[0], xy[1], 0.5))

    food_positions = generate_non_overlapping_positions(
        num_positions=NUM_FOOD,
        radius=FOOD_RADIUS,
        occupied_objects=occupied_objects,
        rng=rng,
    )

    for idx, (_, xy) in enumerate(food_positions):
        level = rng.choice([1, 2])
        create_food(stage, f"/World/food_{level}_{idx}", (xy[0], xy[1], 0.25), level)

    world.reset()
    print("Scene loaded successfully.")
    print("No overlapping placements between robots, obstacles, and food.")

    while simulation_app.is_running():
        world.step(render=True)

    simulation_app.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        import traceback
        traceback.print_exc()
        carb.log_error(f"Python exception: {e}")
        simulation_app.close()