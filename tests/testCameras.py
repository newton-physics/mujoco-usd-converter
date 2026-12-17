# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import pathlib

import mujoco
import usdex.core
import usdex.test
from pxr import Gf, Sdf, Tf, Usd, UsdGeom

import mujoco_usd_converter
from tests.util.ConverterTestCase import ConverterTestCase


class TestCameras(ConverterTestCase):

    def setUp(self):
        super().setUp()
        model = pathlib.Path("./tests/data/cameras.xml")
        asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model, self.tmpDir())
        self.stage: Usd.Stage = Usd.Stage.Open(asset.path)
        self.assertIsValidUsd(self.stage)

    def get_camera(self, path: str) -> UsdGeom.Camera:
        camera = UsdGeom.Camera(self.stage.GetPrimAtPath(path))
        self.assertTrue(camera, msg=f"Camera not found at {path}")
        self.assertTrue(camera.GetPrim().HasAPI("MjcCameraAPI"))
        return camera

    def assert_unauthored(self, prim: Usd.Prim, names: list[str]):
        for name in names:
            self.assertFalse(prim.GetAttribute(name).HasAuthoredValue(), msg=f"{name} is authored on {prim.GetPath()}")

    def test_field_of_view(self):
        camera = self.get_camera("/cameras/Geometry/overhead")
        gf_camera = camera.GetCamera()
        self.assertEqual(gf_camera.projection, Gf.Camera.Perspective)
        self.assertAlmostEqual(gf_camera.GetFieldOfView(Gf.Camera.FOVVertical), 60, places=4)
        # the aspect ratio comes from the offscreen buffer
        self.assertAlmostEqual(gf_camera.aspectRatio, 800 / 600, places=5)
        self.assertTrue(Gf.IsClose(usdex.core.getLocalTransform(camera.GetPrim()).GetTranslation(), Gf.Vec3d(0, 0, 3), 1e-6))
        self.assert_unauthored(camera.GetPrim(), ["mjc:resolution", "mjc:output", "mjc:mode", "mjc:ipd", "mjc:projection"])
        self.assertFalse(camera.GetPrim().GetRelationship("mjc:target").HasAuthoredTargets())

    def test_clipping_range(self):
        # MuJoCo clips relative to the model's extent
        extent = mujoco.MjModel.from_xml_path("./tests/data/cameras.xml").stat.extent
        clipping_range = self.get_camera("/cameras/Geometry/overhead").GetClippingRangeAttr().Get()
        self.assertAlmostEqual(clipping_range[0], 0.02 * extent, places=5)
        self.assertAlmostEqual(clipping_range[1], 40 * extent, places=3)

    def test_orthographic(self):
        camera = self.get_camera("/cameras/Geometry/ortho")
        self.assertEqual(camera.GetProjectionAttr().Get(), UsdGeom.Tokens.orthographic)
        # an orthographic fovy of 1.5 is the height of the view, in tenths of a scene unit
        self.assertAlmostEqual(camera.GetVerticalApertureAttr().Get(), 15, places=4)
        self.assertAlmostEqual(camera.GetHorizontalApertureAttr().Get(), 20, places=4)
        self.assertEqual(camera.GetPrim().GetAttribute("mjc:mode").Get(), "targetbody")
        self.assertEqual(camera.GetPrim().GetRelationship("mjc:target").GetTargets(), [Sdf.Path("/cameras/Geometry/arm")])

    def test_unnamed(self):
        camera = self.get_camera("/cameras/Geometry/Camera")
        prim = camera.GetPrim()
        self.assertFalse(usdex.core.getDisplayName(prim))
        self.assertTrue(Gf.IsClose(usdex.core.getLocalTransform(prim).GetTranslation(), Gf.Vec3d(0, -2, 1), 1e-6))
        self.assertEqual(prim.GetAttribute("mjc:mode").Get(), "targetbodycom")
        self.assertEqual(prim.GetRelationship("mjc:target").GetTargets(), [Sdf.Path("/cameras/Geometry/arm/forearm")])
        self.assertEqual(list(prim.GetAttribute("mjc:output").Get()), ["distance", "normal", "segmentation"])

    def test_pixel_intrinsics(self):
        camera = self.get_camera("/cameras/Geometry/arm/wrist")
        prim = camera.GetPrim()
        self.assertEqual(prim.GetAttribute("mjc:resolution").Get(), Gf.Vec2i(640, 480))
        # apertures and focal length are in tenths of a scene unit, and pixels are 0.0036 / 640 m wide
        self.assertAlmostEqual(camera.GetHorizontalApertureAttr().Get(), 0.036, places=6)
        self.assertAlmostEqual(camera.GetVerticalApertureAttr().Get(), 0.027, places=6)
        self.assertAlmostEqual(camera.GetFocalLengthAttr().Get(), 600 * 0.0036 / 640 * 10, places=6)
        self.assertAlmostEqual(camera.GetHorizontalApertureOffsetAttr().Get(), 10 * 0.0036 / 640 * 10, places=7)
        # MuJoCo's vertical principal point offset is flipped relative to USD's
        self.assertAlmostEqual(camera.GetVerticalApertureOffsetAttr().Get(), 5 * 0.0027 / 480 * 10, places=7)
        self.assertEqual(list(prim.GetAttribute("mjc:output").Get()), ["rgb", "depth"])
        self.assertAlmostEqual(prim.GetAttribute("mjc:ipd").Get(), 0.05, places=6)

        transform = usdex.core.getLocalTransform(prim)
        self.assertTrue(Gf.IsClose(transform.GetTranslation(), Gf.Vec3d(0.1, 0, 0), 1e-6))
        self.assertTrue(Gf.IsClose(transform.GetRotation().TransformDir(Gf.Vec3d(0, 0, -1)), Gf.Vec3d(-1, 0, 0), 1e-6))

    def test_length_intrinsics_in_frame(self):
        camera = self.get_camera("/cameras/Geometry/arm/tn__headcam_h7")
        prim = camera.GetPrim()
        self.assertEqual(usdex.core.getDisplayName(prim), "head cam")
        self.assertEqual(prim.GetAttribute("mjc:resolution").Get(), Gf.Vec2i(320, 240))
        self.assertAlmostEqual(camera.GetHorizontalApertureAttr().Get(), 0.04, places=6)
        self.assertAlmostEqual(camera.GetVerticalApertureAttr().Get(), 0.03, places=6)
        self.assertAlmostEqual(camera.GetFocalLengthAttr().Get(), 0.02, places=6)
        self.assertAlmostEqual(camera.GetHorizontalApertureOffsetAttr().Get(), 0.001, places=6)
        self.assertAlmostEqual(camera.GetVerticalApertureOffsetAttr().Get(), -0.002, places=6)
        # the frame is not represented in the prim hierarchy, so its offset is part of the camera's pose
        self.assertTrue(Gf.IsClose(usdex.core.getLocalTransform(prim).GetTranslation(), Gf.Vec3d(0, 0, 0.3), 1e-6))

    def test_fisheye(self):
        camera = self.get_camera("/cameras/Geometry/arm/fish")
        prim = camera.GetPrim()
        self.assertEqual(camera.GetProjectionAttr().Get(), UsdGeom.Tokens.perspective)
        self.assertEqual(prim.GetAttribute("mjc:projection").Get(), "fisheye")
        self.assertAlmostEqual(camera.GetCamera().GetFieldOfView(Gf.Camera.FOVVertical), 90, places=4)
        self.assertEqual(prim.GetAttribute("mjc:mode").Get(), "trackcom")

    def test_child_body(self):
        camera = self.get_camera("/cameras/Geometry/arm/forearm/tool")
        self.assertEqual(camera.GetPrim().GetAttribute("mjc:mode").Get(), "track")
        self.assertAlmostEqual(camera.GetCamera().GetFieldOfView(Gf.Camera.FOVVertical), 30, places=4)
        # the aspect ratio of a camera with a resolution comes from the resolution rather than the offscreen buffer
        self.assertEqual(camera.GetPrim().GetAttribute("mjc:resolution").Get(), Gf.Vec2i(320, 180))
        self.assertAlmostEqual(camera.GetCamera().aspectRatio, 320 / 180, places=5)
        # the camera is posed within its body rather than the world
        self.assertTrue(Gf.IsClose(usdex.core.getLocalTransform(camera.GetPrim()).GetTranslation(), Gf.Vec3d(0.2, 0, 0), 1e-6))
        world = UsdGeom.XformCache().GetLocalToWorldTransform(camera.GetPrim()).ExtractTranslation()
        self.assertTrue(Gf.IsClose(world, Gf.Vec3d(0.5, 0, 1), 1e-6))

    def test_geometry_layer(self):
        # cameras are not physics, so they are authored only in the geometry layer
        for path in ("/cameras/Geometry/overhead", "/cameras/Geometry/arm/wrist"):
            prim_stack = self.stage.GetPrimAtPath(path).GetPrimStack()
            self.assertEqual(len(prim_stack), 1)
            self.assertIn("Geometry", prim_stack[0].layer.identifier)


class TestCameraWarnings(ConverterTestCase):

    def test_anisotropic_focal_length_warns(self):
        model = pathlib.Path("./tests/data/camera_anisotropic.xml")
        with usdex.test.ScopedDiagnosticChecker(
            self,
            [(Tf.TF_DIAGNOSTIC_WARNING_TYPE, ".*focal lengths that differ by 20.00%.*")],
            level=usdex.core.DiagnosticsLevel.eWarning,
        ):
            asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model, self.tmpDir())
        stage: Usd.Stage = Usd.Stage.Open(asset.path)
        camera = UsdGeom.Camera(stage.GetPrimAtPath("/camera_anisotropic/Geometry/stretched"))
        # the vertical focal length is kept, at 500 pixels that are 0.0027 / 480 m tall
        self.assertAlmostEqual(camera.GetFocalLengthAttr().Get(), 500 * 0.0027 / 480 * 10, places=6)

    def test_world_target_warns(self):
        model = pathlib.Path("./tests/data/camera_world_target.xml")
        with usdex.test.ScopedDiagnosticChecker(
            self,
            [(Tf.TF_DIAGNOSTIC_WARNING_TYPE, ".*targets the world body, which mjc:target cannot express.*")],
            level=usdex.core.DiagnosticsLevel.eWarning,
        ):
            asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model, self.tmpDir())
        stage: Usd.Stage = Usd.Stage.Open(asset.path)
        prim = stage.GetPrimAtPath("/camera_world_target/Geometry/origin")
        self.assertEqual(prim.GetAttribute("mjc:mode").Get(), "targetbody")
        self.assertFalse(prim.GetRelationship("mjc:target").HasAuthoredTargets())

    def test_missing_target_warns(self):
        # MuJoCo cannot compile a camera with an unknown target, so the clipping range falls back to an extent of 1
        model = pathlib.Path("./tests/data/camera_missing_target.xml")
        with usdex.test.ScopedDiagnosticChecker(
            self,
            [
                (Tf.TF_DIAGNOSTIC_WARNING_TYPE, ".*Unable to compile the model to compute the camera clipping range.*"),
                (Tf.TF_DIAGNOSTIC_WARNING_TYPE, ".*Target body 'missing' not found.*"),
            ],
            level=usdex.core.DiagnosticsLevel.eWarning,
        ):
            asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model, self.tmpDir())
        stage: Usd.Stage = Usd.Stage.Open(asset.path)
        camera = UsdGeom.Camera(stage.GetPrimAtPath("/camera_missing_target/Geometry/lost"))
        clipping_range = camera.GetClippingRangeAttr().Get()
        self.assertAlmostEqual(clipping_range[0], 0.01, places=6)
        self.assertAlmostEqual(clipping_range[1], 50, places=4)
        self.assertFalse(camera.GetPrim().GetRelationship("mjc:target").HasAuthoredTargets())
