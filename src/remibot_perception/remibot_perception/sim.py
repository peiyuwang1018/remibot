"""Offscreen Remibot6 MuJoCo sensors built from the installed CAD-derived URDF."""

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from . import frames, messages


def load_robot(urdf_path):
    import mujoco

    root = ET.parse(urdf_path).getroot()
    mesh_dir = urdf_path.resolve().parents[1] / "meshes"
    for mesh in root.iter("mesh"):
        mesh.set("filename", Path(mesh.get("filename")).name)
    extension = ET.SubElement(root, "mujoco")
    ET.SubElement(extension, "compiler", meshdir=str(mesh_dir), discardvisual="false",
                  fusestatic="false", balanceinertia="true", strippath="true")
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    for geom in spec.geoms:
        # Match the sim/il pipeline: group 2 is visual, group 3 collision-only.
        geom.group = 3 if geom.contype or geom.conaffinity else 2
    return spec


def configure_camera(parent, name, pose, optics, factory):
    mount = frames.rotation(pose["rpy_rad"])
    render = frames.quaternion(mount @ frames.RENDER)
    camera = parent.add_camera(name=name, pos=pose["xyz_m"], quat=[render[3], *render[:3]],
                               fovy=float(optics["fovy_deg"]))
    if factory:
        width, height = optics["width"], optics["height"]
        sx, sy = width / factory["width"], height / factory["height"]
        camera.resolution = [width, height]
        camera.sensor_size = [0.01 * width / height, 0.01]
        camera.focal_pixel = [factory["fx"] * sx, factory["fy"] * sy]
        camera.principal_pixel = [(factory["ppx"] + 0.5) * sx - width / 2,
                                  height / 2 - (factory["ppy"] + 0.5) * sy]
    return camera


def factory_color(path):
    if not path:
        return None
    data = json.loads(Path(path).read_text(encoding="utf-8"))["color"]
    if (any(not math.isfinite(data[key]) or data[key] <= 0 for key in ("fx", "fy", "width", "height"))
            or any(not math.isfinite(data[key]) for key in ("ppx", "ppy"))):
        raise ValueError("Invalid exported RealSense factory RGB intrinsics")
    return data


class Scene:
    def __init__(self, urdf, config, factory=None, realtime=False):
        import mujoco

        self.mj = mujoco
        self.config = config
        self.realtime = realtime
        spec = load_robot(Path(urdf))
        world = spec.worldbody
        table = config["table_z_m"]
        world.add_light(pos=[0.35, -0.5, 1.4], dir=[-0.18, 0.25, -1], diffuse=[0.72]*3)
        world.add_light(pos=[-0.2, 0.65, 0.9], dir=[0.2, -0.6, -0.8], diffuse=[0.38]*3)
        box = mujoco.mjtGeom.mjGEOM_BOX
        world.add_geom(name="table", type=box, pos=[0.14, 0, table-0.02], size=[0.65, 0.51, 0.02],
                       rgba=[0.73, 0.76, 0.81, 1])
        world.add_geom(name="adapter", type=box, pos=[-0.0425, 0, table/2], size=[0.0875, 0.04, -table/2],
                       rgba=[0.32, 0.34, 0.40, 1])
        for name, target in config["targets"].items():
            world.add_geom(name=name, type=box, pos=target["xyz_m"], size=target["half_size_m"], rgba=target["rgba"])
        world.add_camera(name="overview", pos=[0.9, -0.95, 0.78], xyaxes=[0.73, 0.69, 0, -0.34, 0.36, 0.86],
                         fovy=45)
        for name, pose in config["mounts"].items():
            parent = spec.body(pose["parent"])
            configure_camera(parent, name, pose, config["optics"][name], factory if name == frames.EXTERNAL else None)
            matrix = frames.rotation(pose["rpy_rad"])
            q = frames.quaternion(matrix)
            # Bounding envelopes for screening, with the lens at the front face.
            size = np.array([0.013, 0.048, 0.013] if name == frames.EXTERNAL else [0.013, 0.017, 0.012])
            parent.add_geom(name=name + "_envelope", type=box, group=4, size=size,
                            pos=np.asarray(pose["xyz_m"]) - matrix[:, 0] * size[0], quat=[q[3], *q[:3]])
        spec.visual.global_.offwidth = max(800, *(v["width"] for v in config["optics"].values()))
        spec.visual.global_.offheight = max(600, *(v["height"] for v in config["optics"].values()))
        if realtime:
            spec.visual.quality.offsamples = 0
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.options = mujoco.MjvOption()
        self.options.geomgroup[3:] = 0
        self.renderers = {}
        self.optics = {}
        self.joints = [joint.name for joint in spec.joints if joint.name.startswith("joint")] + ["finger_left"]
        self.indices = {name: self.model.jnt_qposadr[self.model.joint(name).id]
                        for name in (*self.joints, "finger_right")}
        for name, optics in config["optics"].items():
            width, height = optics["width"], optics["height"]
            if name == frames.EXTERNAL and factory:
                index = self.model.camera(name).id
                intrinsic = self.model.cam_intrinsic[index] * np.tile(
                    np.array([width, height]) / self.model.cam_sensorsize[index], 2)
                fx, fy, px, py = map(float, intrinsic)
                cx, cy = (width-1)/2 + px, (height-1)/2 - py
            else:
                fx = fy = height / (2 * math.tan(math.radians(optics["fovy_deg"]) / 2))
                cx, cy = (width-1)/2, (height-1)/2
            self.optics[name] = messages.info(width, height, [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
                                              [0.0]*5, "plumb_bob")
        self.set_joints({})

    def set_joints(self, values):
        for name, value in values.items():
            joint = self.model.joint(name)
            if not joint.range[0] - 1e-8 <= value <= joint.range[1] + 1e-8:
                raise ValueError(f"{name} outside URDF limits: {value}")
            self.data.qpos[self.indices[name]] = value
        self.data.qpos[self.indices["finger_right"]] = self.data.qpos[self.indices["finger_left"]]
        self.mj.mj_forward(self.model, self.data)

    def render(self, name, kind="rgb"):
        optics = self.optics.get(name)
        width, height = (optics.width, optics.height) if optics else (800, 600)
        key = width, height
        renderer = self.renderers.get(key)
        if renderer is None:
            renderer = self.mj.Renderer(self.model, height=height, width=width)
            self.renderers[key] = renderer
        renderer.update_scene(self.data, camera=name, scene_option=self.options)
        if self.realtime:
            renderer.scene.flags[self.mj.mjtRndFlag.mjRND_SHADOW] = 0
            renderer.scene.flags[self.mj.mjtRndFlag.mjRND_REFLECTION] = 0
        if kind == "depth":
            renderer.enable_depth_rendering()
        if kind == "segmentation":
            renderer.enable_segmentation_rendering()
        try:
            image = renderer.render()
        finally:
            renderer.disable_depth_rendering()
            renderer.disable_segmentation_rendering()
        if kind == "depth":
            far = self.model.vis.map.zfar * self.model.stat.extent
            image[image >= 0.999 * far] = np.nan
        return image

    def close(self):
        for renderer in self.renderers.values():
            renderer.close()

    def camera_coordinates(self, name, world):
        camera = self.data.camera(name)
        return (np.asarray(world) - camera.xpos) @ camera.xmat.reshape(3, 3) @ np.diag([1, -1, -1])

    def project(self, name, world):
        xyz = self.camera_coordinates(name, world)
        info = self.optics[name]
        with np.errstate(divide="ignore", invalid="ignore"):
            uv = xyz[..., :2] / xyz[..., 2:] * [info.k[0], info.k[4]] + [info.k[2], info.k[5]]
        return uv, xyz[..., 2]

    def visible(self, name, point):
        uv, z = self.project(name, point)
        info = self.optics[name]
        if z <= 0 or np.any(uv < 0) or np.any(uv >= [info.width, info.height]):
            return "outside"
        start = self.data.camera(name).xpos
        displacement = point - start
        length = np.linalg.norm(displacement)
        geom = np.array([-1], np.int32)
        raygroups = np.array([1, 1, 1, 0, 0, 0], np.uint8)
        hit = self.mj.mj_ray(self.model, self.data, start, displacement / length, raygroups, True, -1, geom)
        if 0 < hit < length - 0.005:
            body = int(self.model.geom_bodyid[geom[0]])
            return "robot_occluded" if body else "scene_occluded"
        return "visible"

    def clearance(self, name):
        camera = self.model.geom(name + "_envelope").id
        collision = np.flatnonzero((self.model.geom_group == 3) | (self.model.geom_group == 0))
        return float(min(self.mj.mj_geomDistance(self.model, self.data, camera, int(i), 0.1, None) for i in collision))


def colored_cloud(depth, rgb, info, stride):
    y, x = np.indices(depth.shape, dtype=np.float32)
    selection = np.s_[::stride, ::stride]
    z = depth[selection]
    valid = np.isfinite(z) & (z > 0)
    z = z[valid]
    x = x[selection][valid]
    y = y[selection][valid]
    return np.column_stack(((x-info.k[2])*z/info.k[0], (y-info.k[5])*z/info.k[4], z)), rgb[selection][valid]
