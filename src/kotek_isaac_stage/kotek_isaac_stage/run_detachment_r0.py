#!/usr/bin/env python3
"""Open an unsaved no-magnet wall scene with a loose, shelf-supported box."""
import argparse
import os
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '79':
        raise SystemExit('R0 uses isolated ROS domain 79')
    config = yaml.safe_load(args.config.read_text())
    from isaacsim import SimulationApp

    app = SimulationApp({'headless': args.headless, 'renderer': 'RayTracedLighting'})
    node = None
    try:
        import numpy as np
        import omni.usd
        import rclpy
        from geometry_msgs.msg import PoseArray, Pose
        from isaacsim.core.api import World
        from isaacsim.core.experimental.prims import RigidPrim
        from isaacsim.core.utils import extensions
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Gf, UsdGeom, UsdPhysics
        import physics_tuning as pt
        from build_wall_stage import SENSOR_CAM_PATHS

        extensions.enable_extension('isaacsim.ros2.bridge')
        app.update()
        context = omni.usd.get_context()
        path = Path(__file__).resolve().parents[1] / 'usd/kotek_scout_piper_wall_demo.usd'
        if not context.open_stage(str(path)):
            raise RuntimeError(f'Cannot open {path}')
        stage = context.get_stage()
        from pxr import Usd
        # PhysX writes simulated transforms to the root layer. A stronger
        # session-layer transform would freeze the rendered box at its start.
        # The root edits live in memory and this runner never saves the stage.
        with Usd.EditContext(stage, stage.GetRootLayer()):
            for path in ['/World/kotek_magnet_graph', '/World/kotek_camera_graph',
                         '/World/kotek_wall_sensor_graph', *SENSOR_CAM_PATHS]:
                prim = stage.GetPrimAtPath(path)
                if prim:
                    prim.SetActive(False)
            center = config['sensor_world']
            size = config['sensor_size']
            shelf_size = config['shelf_size']
            shelf_center = [config['wall_face_world_x'] - shelf_size[0] / 2,
                            center[1], center[2] - (size[2] + shelf_size[2]) / 2]
            for name, xyz, dimensions, color in (
                ('R0Sensor', center, size, (0.08, 0.32, 0.92)),
                ('R0Shelf', shelf_center, shelf_size, (0.88, 0.55, 0.08)),
            ):
                cube = UsdGeom.Cube.Define(stage, '/World/' + name)
                cube.CreateSizeAttr(1.0)
                cube.AddTranslateOp().Set(Gf.Vec3d(*xyz))
                cube.AddScaleOp().Set(Gf.Vec3f(*dimensions))
                cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
                prim = cube.GetPrim()
                UsdPhysics.CollisionAPI.Apply(prim)
                if name == 'R0Sensor':
                    UsdPhysics.RigidBodyAPI.Apply(prim)
                    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(pt.SENSOR_CAM_MASS)
                    material = pt.define_physics_material(
                        stage, '/World/R0SensorMaterial', pt.SENSOR_CAM_STATIC_FRICTION,
                        pt.SENSOR_CAM_DYNAMIC_FRICTION, pt.SENSOR_CAM_RESTITUTION)
                    pt.bind_physics_material(prim, material)
                    pt.apply_graspable_rigid_body_tuning(
                        prim, contact_offset=pt.SENSOR_CAM_CONTACT_OFFSET,
                        rest_offset=pt.SENSOR_CAM_REST_OFFSET,
                        max_linear_velocity=pt.SENSOR_CAM_MAX_LINEAR_VELOCITY,
                        linear_damping=pt.SENSOR_CAM_LINEAR_DAMPING,
                        angular_damping=pt.SENSOR_CAM_ANGULAR_DAMPING)
                else:
                    material = pt.define_physics_material(
                        stage, '/World/R0ShelfMaterial', 0.12, 0.08, 0.0)
                    pt.bind_physics_material(prim, material)
        for _ in range(15):
            app.update()
        if not args.headless:
            set_camera_view(eye=[-0.45, -1.45, 0.80], target=[0.25, -0.1, 0.4])
        world = World(stage_units_in_meters=1.0, physics_dt=1 / pt.EFFECTIVE_PHYSICS_RATE_HZ,
                      rendering_dt=1 / 60, set_defaults=False)
        world.reset()
        tracked = [stage.GetPrimAtPath(path) for path in (
            '/World/piper/Geometry/base_link',
            '/World/piper/Geometry/base_link/link1/link2/link3/link4/link5/link6',
            '/World/R0Sensor')]
        if not all(tracked):
            raise RuntimeError('R0 pose tracker prim missing')
        for _ in range(15):
            app.update()
        box_tracker = RigidPrim('/World/R0Sensor')
        rclpy.init()
        node = rclpy.create_node('r0_isaac_observer')
        publisher = node.create_publisher(PoseArray, '/r0/world_poses', 10)
        print('R0 scene playing: no magnet, passive shelf, world pose feedback', flush=True)
        last_publish = -1.
        while app.is_running():
            app.update()
            if world.current_time <= last_publish + 0.04:
                continue
            last_publish = world.current_time
            transforms = UsdGeom.XformCache()
            msg = PoseArray()
            msg.header.frame_id = 'world'
            seconds = int(last_publish)
            msg.header.stamp.sec = seconds
            msg.header.stamp.nanosec = int((last_publish - seconds) * 1e9)
            for prim in tracked:
                transform = transforms.GetLocalToWorldTransform(prim).RemoveScaleShear()
                orientation = transform.ExtractRotationQuat()
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = transform.ExtractTranslation()
                pose.orientation.w = orientation.GetReal()
                pose.orientation.x, pose.orientation.y, pose.orientation.z = orientation.GetImaginary()
                msg.poses.append(pose)
            box_positions, box_rotations = box_tracker.get_world_poses()
            position = np.asarray(box_positions)[0]
            w, x, y, z = np.asarray(box_rotations)[0]
            box_pose = msg.poses[-1]
            box_pose.position.x, box_pose.position.y, box_pose.position.z = map(float, position)
            box_pose.orientation.w, box_pose.orientation.x, box_pose.orientation.y, (
                box_pose.orientation.z) = map(float, [w, x, y, z])
            publisher.publish(msg)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        app.close()


if __name__ == '__main__':
    main()
