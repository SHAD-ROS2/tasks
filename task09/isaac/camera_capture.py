"""Render a fixed elbow in two lighting conditions with Isaac Sim 5.1.0."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import time

HERE = Path(__file__).resolve().parent
WIDTH, HEIGHT = 640, 400
CAMERA_XYZ = (0.13, -0.06, 0.62)
FRAME = "elbow_camera_optical"
GRAPH = "/ClassCameraBridge"


def build_scene(stage):
    from isaacsim.core.utils.semantics import add_labels
    from pxr import Sdf, UsdGeom, UsdLux, UsdPhysics

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.Xform.Define(stage, "/World")
    arm = UsdGeom.Xform.Define(stage, "/World/ArmPose")
    arm.AddRotateZOp().Set(math.degrees(-0.45))
    # Reference the same geometry used in the dynamic Lab asset. For the
    # camera experiment the pose is staged explicitly and stays stationary.
    for dest, source in (("/World/Base", "base"), ("/World/ArmPose/Link", "forearm")):
        prim = stage.DefinePrim(dest)
        prim.GetReferences().AddReference(str(HERE / "elbow.usda"), Sdf.Path(f"/Elbow/{source}/Shape"))
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    add_labels(stage.GetPrimAtPath("/World/ArmPose/Link"), labels=["forearm"], instance_name="class")
    table = UsdGeom.Cube.Define(stage, "/World/Table")
    table.CreateSizeAttr(1.0)
    table.AddTranslateOp().Set((0, 0, -0.17))
    table.AddScaleOp().Set((1.5, 1.5, 0.02))
    table.CreateDisplayColorAttr([(0.24, 0.29, 0.31)])
    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    camera = UsdGeom.Camera.Define(stage, "/World/Camera")
    camera.AddTranslateOp().Set(CAMERA_XYZ)
    # USD camera points along local -Z with +Y up, looking down on the link.
    camera.CreateHorizontalApertureAttr(28.0)
    camera.CreateVerticalApertureAttr(28.0 * HEIGHT / WIDTH)
    camera.CreateFocalLengthAttr(32.0)
    camera.CreateClippingRangeAttr((0.01, 10.0))
    return light, camera


def setup_bridge(camera):
    import omni.graph.core as og

    lens = camera.GetFocalLengthAttr().Get()
    fx = WIDTH * lens / camera.GetHorizontalApertureAttr().Get()
    fy = HEIGHT * lens / camera.GetVerticalApertureAttr().Get()
    cx, cy = WIDTH / 2, HEIGHT / 2
    k = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
    nodes = {
        "Image": "ROS2PublishImage", "Info": "ROS2PublishCameraInfo",
        "Clock": "ROS2PublishClock", "TF": "ROS2PublishRawTransformTree",
    }
    values = [
        ("Image.inputs:topicName", "/elbow_camera/image_raw"), ("Image.inputs:encoding", "rgb8"),
        ("Image.inputs:bufferSize", WIDTH * HEIGHT * 3),
        ("Info.inputs:topicName", "/elbow_camera/camera_info"),
        ("Info.inputs:k", k), ("Info.inputs:r", [1, 0, 0, 0, 1, 0, 0, 0, 1]),
        ("Info.inputs:p", [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0]),
        ("Info.inputs:projectionType", "pinhole"),
        ("Info.inputs:physicalDistortionModel", "plumb_bob"),
        ("Info.inputs:physicalDistortionCoefficients", [0.0] * 5),
        ("Clock.inputs:topicName", "/clock"),
        ("TF.inputs:topicName", "/tf_static"), ("TF.inputs:staticPublisher", True),
        ("TF.inputs:parentFrameId", "world"), ("TF.inputs:childFrameId", FRAME),
        ("TF.inputs:translation", CAMERA_XYZ), ("TF.inputs:rotation", [1, 0, 0, 0]),
    ]
    for name in ("Image", "Info"):
        values.extend([(f"{name}.inputs:frameId", FRAME), (f"{name}.inputs:width", WIDTH),
                       (f"{name}.inputs:height", HEIGHT)])
    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": GRAPH, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("Tick", "omni.graph.action.OnImpulseEvent"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context")] +
                           [(name, "isaacsim.ros2.bridge." + node) for name, node in nodes.items()],
        keys.CONNECT: [("Tick.outputs:execOut", f"{name}.inputs:execIn") for name in nodes] +
                      [("Context.outputs:context", f"{name}.inputs:context") for name in nodes],
        keys.SET_VALUES: values,
    })
    return k


def publish(rgb, stamp):
    import omni.graph.core as og

    for name in ("Image", "Info", "Clock", "TF"):
        og.Controller.set(og.Controller.attribute(f"{GRAPH}/{name}.inputs:timeStamp"), stamp)
    og.Controller.set(og.Controller.attribute(f"{GRAPH}/Image.inputs:data"), rgb.ravel())
    og.Controller.set(og.Controller.attribute(f"{GRAPH}/Tick.state:enableImpulse"), True)


def run(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from PIL import Image

    if not args.images_only:
        enable_extension("isaacsim.ros2.bridge")
        app.update()
    context = omni.usd.get_context()
    context.new_stage()
    stage = context.get_stage()
    light, camera = build_scene(stage)
    k = None if args.images_only else setup_bridge(camera)
    rep.orchestrator.set_capture_on_play(False)
    product = rep.create.render_product("/World/Camera", (WIDTH, HEIGHT))
    color = rep.AnnotatorRegistry.get_annotator("rgb")
    semantics = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
    color.attach(product)
    semantics.attach(product)

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    app.update()
    manifest = {"source": "Isaac Sim 5.1.0 / Replicator", "width": WIDTH, "height": HEIGHT,
                "frame_id": FRAME, "camera_xyz_m": CAMERA_XYZ, "ros_bridge_requested": not args.images_only,
                "camera_k": k, "frames": []}
    last_stamp = -1
    for condition, intensity in (("bright", 1800.0), ("dim", 150.0)):
        light.CreateIntensityAttr().Set(intensity)
        for i in range(args.frames_per_light):
            rep.orchestrator.step(rt_subframes=4, delta_time=1 / 20, pause_timeline=False)
            stamp = timeline.get_current_time()
            if stamp <= last_stamp:
                raise RuntimeError(f"Timeline did not advance: {last_stamp} -> {stamp}")
            last_stamp = stamp
            rgb = np.ascontiguousarray(color.get_data()[:, :, :3], dtype=np.uint8)
            if rgb.shape != (HEIGHT, WIDTH, 3):
                raise RuntimeError(f"Unexpected image shape: {rgb.shape}")
            # Capture data from both annotators before advancing to another captured frame.
            if i == args.frames_per_light - 1:
                result = semantics.get_data()
                ids = [int(idx) for idx, tags in result["info"]["idToLabels"].items()
                       if tags.get("class") == "forearm"]
                mask = np.isin(result["data"].reshape(HEIGHT, WIDTH), ids)
                if not mask.any() or mask.all():
                    raise RuntimeError("The forearm class has no usable mask; check labels and camera pose")
                rgb_name, mask_name = f"{condition}-rgb.png", f"{condition}-mask.png"
                Image.fromarray(rgb).save(args.out / rgb_name)
                Image.fromarray(mask.astype(np.uint8) * 255).save(args.out / mask_name)
                manifest["frames"].append({"condition": condition, "intensity": intensity,
                    "stamp_s": stamp, "rgb": rgb_name, "mask": mask_name,
                    "rgb8_sha256": hashlib.sha256(rgb.tobytes()).hexdigest()})
            if not args.images_only:
                publish(rgb, stamp)
                app.update()
                time.sleep(0.10)
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    timeline.stop()
    color.detach(product)
    semantics.detach(product)
    product.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="New capture directory")
    parser.add_argument("--frames-per-light", type=int, default=60)
    parser.add_argument("--images-only", action="store_true", help="Skip the ROS bridge")
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()
    if args.frames_per_light < 1:
        parser.error("--frames-per-light must be positive")
    args.out.mkdir(parents=True, exist_ok=False)
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui, "renderer": "RayTracedLighting"})
    try:
        run(app, args)
    finally:
        app.close()
