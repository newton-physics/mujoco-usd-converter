# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import math

import mujoco
import usdex.core
from pxr import Gf, Tf, Usd, Vt

from .data import ConversionData, Tokens
from .utils import set_schema_attribute, set_transform

__all__ = ["convert_camera_targets", "convert_cameras", "get_camera_name"]


def get_camera_name(camera: mujoco.MjsCamera) -> str:
    return camera.name if camera.name else "Camera"


def convert_cameras(parent: Usd.Prim, body: mujoco.MjsBody, data: ConversionData):
    safe_names = data.name_cache.getPrimNames(parent, [get_camera_name(x) for x in body.cameras])
    for camera, safe_name in zip(body.cameras, safe_names):
        convert_camera(parent, safe_name, camera, data)


def convert_camera(parent: Usd.Prim, name: str, camera: mujoco.MjsCamera, data: ConversionData) -> Usd.Prim:
    usd_camera = usdex.core.defineCamera(parent, name, get_gf_camera(camera, data))
    camera_prim = usd_camera.GetPrim()
    # defineCamera reads the Gf.Camera transform in world space, so it authors the inverse of the parent's
    # world transform; reset it before set_transform composes the camera's pose with it
    usdex.core.setLocalTransform(camera_prim, Gf.Transform())
    if name != camera.name and camera.name:
        usdex.core.setDisplayName(camera_prim, camera.name)
    # USD and MuJoCo cameras both look along their -Z axis with +Y up, so the pose carries over unchanged
    set_transform(usd_camera, camera, data.spec)

    camera_prim.ApplyAPI("MjcCameraAPI")
    if has_intrinsics(camera) or has_resolution(camera):
        # MuJoCo's USD decoder reads an authored resolution as a request for intrinsic parameters
        camera_prim.GetAttribute("mjc:resolution").Set(Gf.Vec2i(int(camera.resolution[0]), int(camera.resolution[1])))
    set_schema_attribute(camera_prim, "mjc:output", Vt.TokenArray(get_output_tokens(camera.output)))
    set_schema_attribute(camera_prim, "mjc:mode", get_mode_token(camera.mode))
    set_schema_attribute(camera_prim, "mjc:ipd", float(camera.ipd))
    if camera.proj == mujoco.mjtProjection.mjPROJ_FISHEYE:
        set_schema_attribute(camera_prim, "mjc:projection", "fisheye")
    if camera.targetbody:
        data.camera_targets.append((camera_prim, camera.targetbody))
    return camera_prim


def convert_camera_targets(data: ConversionData):
    """Target the camera bodies, which are only known once every body has been converted."""
    for camera_prim, body_name in data.camera_targets:
        if body_name == data.spec.worldbody.name:
            # MuJoCo's USD decoder resolves mjc:target by prim path, so it cannot load a camera that targets the default prim
            Tf.Warn(f"Camera '{camera_prim.GetPath()}' targets the world body, which mjc:target cannot express; the target is not converted")
        elif body_name in data.references[Tokens.PhysicsBodies]:
            camera_prim.GetRelationship("mjc:target").SetTargets([data.references[Tokens.PhysicsBodies][body_name].GetPath()])
        else:
            Tf.Warn(f"Target body '{body_name}' not found for camera '{camera_prim.GetPath()}'")


def has_resolution(camera: mujoco.MjsCamera) -> bool:
    return tuple(camera.resolution) != (1, 1)


def has_intrinsics(camera: mujoco.MjsCamera) -> bool:
    return camera.sensor_size[0] > 0 and camera.sensor_size[1] > 0


def get_gf_camera(camera: mujoco.MjsCamera, data: ConversionData) -> Gf.Camera:
    gf_camera = Gf.Camera()
    gf_camera.clippingRange = get_clipping_range(data)
    if has_resolution(camera):
        aspect_ratio = camera.resolution[0] / camera.resolution[1]
    else:
        aspect_ratio = data.spec.visual.global_.offwidth / data.spec.visual.global_.offheight

    if camera.proj == mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC:
        # an orthographic fovy is the height of the view in length units
        gf_camera.projection = Gf.Camera.Orthographic
        gf_camera.verticalAperture = float(camera.fovy) / Gf.Camera.APERTURE_UNIT
        gf_camera.horizontalAperture = gf_camera.verticalAperture * aspect_ratio
    elif has_intrinsics(camera):
        # resolve intrinsics as MuJoCo's compiler does, where pixel values override length values
        sensor_size = [float(x) for x in camera.sensor_size]
        density = [camera.resolution[i] / sensor_size[i] for i in range(2)]
        focal = [to_length(camera.focal_pixel[i], camera.focal_length[i], density[i]) for i in range(2)]
        principal = [to_length(camera.principal_pixel[i], camera.principal_length[i], density[i]) for i in range(2)]
        # the spec stores intrinsics as float32, so equal focal lengths can differ in their last bits
        if not math.isclose(focal[0], focal[1], rel_tol=1e-5):
            difference = abs(focal[0] - focal[1]) / focal[1]
            Tf.Warn(
                f"Camera '{camera.name}' has horizontal and vertical focal lengths that differ by {difference:.2%}, which USD cannot express; "
                "using the vertical focal length"
            )
        gf_camera.horizontalAperture = sensor_size[0] / Gf.Camera.APERTURE_UNIT
        gf_camera.verticalAperture = sensor_size[1] / Gf.Camera.APERTURE_UNIT
        gf_camera.focalLength = focal[1] / Gf.Camera.FOCAL_LENGTH_UNIT
        # MuJoCo's vertical principal offset points the other way from USD's vertical aperture offset
        gf_camera.horizontalApertureOffset = principal[0] / Gf.Camera.APERTURE_UNIT
        gf_camera.verticalApertureOffset = -principal[1] / Gf.Camera.APERTURE_UNIT
    else:
        gf_camera.SetPerspectiveFromAspectRatioAndFieldOfView(aspect_ratio, float(camera.fovy), Gf.Camera.FOVVertical)
    return gf_camera


def to_length(pixels: float, length: float, density: float) -> float:
    return float(pixels) / density if pixels else float(length)


def get_clipping_range(data: ConversionData) -> Gf.Range1f:
    """MuJoCo clips at znear and zfar, which are relative to the model's extent."""
    try:
        extent = data.get_model().stat.extent
    except Exception as e:
        Tf.Warn(f"Unable to compile the model to compute the camera clipping range, using an extent of 1: {e}")
        extent = 1.0
    return Gf.Range1f(float(data.spec.visual.map.znear * extent), float(data.spec.visual.map.zfar * extent))


def get_output_tokens(output: int) -> list[str]:
    tokens = []
    if output & mujoco.mjtCamOutBit.mjCAMOUT_RGB:
        tokens.append("rgb")
    if output & mujoco.mjtCamOutBit.mjCAMOUT_DEPTH:
        tokens.append("depth")
    if output & mujoco.mjtCamOutBit.mjCAMOUT_DIST:
        tokens.append("distance")
    if output & mujoco.mjtCamOutBit.mjCAMOUT_NORMAL:
        tokens.append("normal")
    if output & mujoco.mjtCamOutBit.mjCAMOUT_SEG:
        tokens.append("segmentation")
    return tokens


def get_mode_token(mode: mujoco.mjtCamLight) -> str:
    if mode == mujoco.mjtCamLight.mjCAMLIGHT_TRACK:
        return "track"
    elif mode == mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM:
        return "trackcom"
    elif mode == mujoco.mjtCamLight.mjCAMLIGHT_TARGETBODY:
        return "targetbody"
    elif mode == mujoco.mjtCamLight.mjCAMLIGHT_TARGETBODYCOM:
        return "targetbodycom"
    return "fixed"
