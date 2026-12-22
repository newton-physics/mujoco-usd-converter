# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import pathlib

import mujoco
import numpy as np
import usd_validation_nvidia
import usdex.core
import usdex.test
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade

import mujoco_usd_converter
from tests.util.ConverterTestCase import ConverterTestCase

SIZE = np.array([0.05, 0.1, 0.2])
COLLIDERS = ["size", "transform", "fromto", "fitted", "framed", "Ellipsoid", "shell", "mass", "density", "material"]


class TestEllipsoid(ConverterTestCase):
    def setUp(self):
        super().setUp()
        self.model = pathlib.Path("./tests/data/ellipsoids.xml")
        warnings = [f"Ellipsoid '{name}' is approximated by a mesh, as USD has no ellipsoid type" for name in ["visual", *COLLIDERS, "site"]]
        # the mesh has no texture coordinates
        warnings.insert(1, "Binding a textured Material '/ellipsoids/Materials/Grid' to a Mesh Prim .* will discard textures at render time")
        with usdex.test.ScopedDiagnosticChecker(
            self,
            [(Tf.TF_DIAGNOSTIC_WARNING_TYPE, warning) for warning in warnings],
            level=usdex.core.DiagnosticsLevel.eWarning,
        ):
            asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(self.model, self.tmpDir())
        self.stage: Usd.Stage = Usd.Stage.Open(asset.path)
        self.assertIsValidUsd(self.stage)

    def get_prim(self, name: str) -> Usd.Prim:
        prim = self.stage.GetPrimAtPath(f"/ellipsoids/Geometry/{'' if name == 'visual' else 'body/'}{name}")
        self.assertTrue(prim.IsA(UsdGeom.Mesh), name)
        return prim

    def test_references_one_mesh(self):
        """Every ellipsoid references the same mesh in the geometry library, scaled by its semi-axes."""
        points = self.get_prim("size").GetAttribute("points")
        self.assertEqual(self.get_prim("size").GetAttribute("xformOp:scale").Get(), Gf.Vec3f(*SIZE))
        for name in ["visual", *COLLIDERS, "site"]:
            with self.subTest(name=name):
                spec = self.get_prim(name).GetAttribute("points").GetPropertyStack()[-1]
                self.assertEqual(pathlib.Path(spec.layer.identifier).name, "GeometryLibrary.usdc")
                self.assertEqual(spec, points.GetPropertyStack()[-1])

    def test_matches_compiled_model(self):
        """The points lie on the ellipsoid that MuJoCo compiles, within the tolerance of the tessellation."""
        model = mujoco.MjModel.from_xml_path(str(self.model))
        elements = {name: model.geom(name) for name in ["visual", *COLLIDERS] if name != "Ellipsoid"}
        elements["site"] = model.site("site")
        for name, element in elements.items():
            with self.subTest(name=name):
                prim = self.get_prim(name)
                points = np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=np.float64)
                transform = np.array(UsdGeom.Xformable(prim).GetLocalTransformation())
                points = (np.column_stack([points, np.ones(len(points))]) @ transform)[:, :3]
                rotation = np.empty(9)
                mujoco.mju_quat2Mat(rotation, element.quat)
                # 1 for points that are exactly on the compiled ellipsoid
                radii = np.linalg.norm((points - element.pos) @ rotation.reshape(3, 3) / element.size, axis=1)
                np.testing.assert_allclose(radii, radii.mean(), rtol=1e-5)
                self.assertAlmostEqual(radii.mean(), 1.0115, places=3)

    def test_volume(self):
        """The mesh has the volume of the ellipsoid, so that a density gives it the same mass."""
        mesh = UsdGeom.Mesh(self.get_prim("size"))
        self.assertEqual(set(mesh.GetFaceVertexCountsAttr().Get()), {3})
        triangles = np.array(mesh.GetPointsAttr().Get(), dtype=np.float64)[np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
        volume = np.linalg.det(triangles * SIZE).sum() / 6
        self.assertAlmostEqual(volume / (4 / 3 * np.pi * SIZE.prod()), 1.0, places=6)

    def test_closed_surface(self):
        """Two triangles share each edge, in opposite directions."""
        indices = np.array(UsdGeom.Mesh(self.get_prim("size")).GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        edges = {(face[i], face[(i + 1) % 3]) for face in indices.tolist() for i in range(3)}
        self.assertEqual(len(edges), indices.size)
        self.assertEqual(edges, {(b, a) for a, b in edges})

    def test_normals(self):
        """The normals are smooth and point out of the unit sphere, before the scale is applied."""
        prim = self.get_prim("size")
        primvar = UsdGeom.PrimvarsAPI(prim).GetPrimvar("normals")
        self.assertEqual(primvar.GetInterpolation(), UsdGeom.Tokens.vertex)
        points = np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), dtype=np.float64)
        expected = points / np.linalg.norm(points, axis=1, keepdims=True)
        np.testing.assert_allclose(np.array(primvar.ComputeFlattened()), expected, atol=1e-5)

    def test_colliders(self):
        for name in COLLIDERS:
            with self.subTest(name=name):
                prim = self.get_prim(name)
                self.assertTrue(prim.HasAPI(UsdPhysics.CollisionAPI))
                self.assertTrue(prim.HasAPI("MjcCollisionAPI"))
                self.assertTrue(prim.HasAPI("NewtonMeshCollisionAPI"))
                self.assertEqual(UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get(), UsdPhysics.Tokens.convexHull)
                # every point is on the hull, so none may be dropped
                self.assertEqual(prim.GetAttribute("newton:maxHullVertices").Get(), len(UsdGeom.Mesh(prim).GetPointsAttr().Get()))

    def test_visual(self):
        prim = self.get_prim("visual")
        self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI))
        self.assertFalse(prim.HasAPI(UsdPhysics.MeshCollisionAPI))

    def test_mass(self):
        mass = UsdPhysics.MassAPI(self.get_prim("mass"))
        self.assertEqual(mass.GetMassAttr().Get(), 2)
        self.assertFalse(mass.GetDensityAttr().HasAuthoredValue())
        density = UsdPhysics.MassAPI(self.get_prim("density"))
        self.assertEqual(density.GetDensityAttr().Get(), 300)
        self.assertFalse(density.GetMassAttr().HasAuthoredValue())

    def test_shell_inertia(self):
        self.assertEqual(self.get_prim("shell").GetAttribute("newton:massModel").Get(), "shell")
        self.assertFalse(self.get_prim("size").HasAPI("NewtonMassAPI"))

    def test_material(self):
        material, _ = UsdShade.MaterialBindingAPI(self.get_prim("material")).ComputeBoundMaterial()
        self.assertEqual(material.GetPath(), "/ellipsoids/Materials/Red")

    def test_site(self):
        prim = self.get_prim("site")
        self.assertTrue(prim.HasAPI("NewtonSiteAPI"))
        self.assertTrue(prim.HasAPI("MjcSiteAPI"))
        self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI))
        self.assertEqual(UsdGeom.Imageable(prim).GetPurposeAttr().Get(), UsdGeom.Tokens.guide)


class TestEllipsoidMeshLibrary(ConverterTestCase):
    def convert(self, assets: str, geoms: str) -> Usd.Stage:
        model = pathlib.Path(self.tmpDir()) / "model.xml"
        model.write_text(f'<mujoco model="model"><compiler discardvisual="true"/><asset>{assets}</asset><worldbody>{geoms}</worldbody></mujoco>')
        stage = Usd.Stage.Open(mujoco_usd_converter.Converter().convert(model, model.parent / "output").path)
        self.assertIsValidUsd(stage)
        return stage

    def test_with_discarded_visual_mesh(self):
        """An inline mesh is read from a separate compile when discardvisual is set, which must not lose the ellipsoid mesh."""
        stage = self.convert('<mesh name="cube" builtin="sphere" params="1"/>', '<geom name="ellipsoid" type="ellipsoid" size="0.05 0.1 0.2"/>')
        self.assertTrue(stage.GetPrimAtPath("/model/Geometry/ellipsoid").IsA(UsdGeom.Mesh))

    def test_with_mesh_named_ellipsoid(self):
        """A mesh of the model may have the name that the converter uses for its own mesh."""
        # MuJoCo's builtin meshes have no normals
        self.validationEngine.disable_rule(usd_validation_nvidia.NormalsExistChecker)
        stage = self.convert(
            '<mesh name="Ellipsoid" builtin="sphere" params="1"/>',
            '<geom name="mesh" type="mesh" mesh="Ellipsoid"/><geom name="ellipsoid" type="ellipsoid" size="0.05 0.1 0.2"/>',
        )
        counts = [len(UsdGeom.Mesh.Get(stage, f"/model/Geometry/{name}").GetPointsAttr().Get()) for name in ("mesh", "ellipsoid")]
        self.assertEqual(counts, [42, 162])

    def test_without_ellipsoids(self):
        """The geometry library has no ellipsoid mesh when the model has none, and does not exist without meshes."""
        self.convert("", '<geom name="box" type="box" size="1 1 1"/>')
        self.assertFalse((pathlib.Path(self.tmpDir()) / "output" / "Payload" / "GeometryLibrary.usdc").exists())
