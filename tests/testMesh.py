# SPDX-FileCopyrightText: Copyright (c) 2025-2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

import pathlib

import usdex.core
import usdex.test
from pxr import Sdf, Tf, Usd, UsdGeom, UsdShade

import mujoco_usd_converter
from tests.util.ConverterTestCase import ConverterTestCase


class TestMesh(ConverterTestCase):

    def test_mesh_conversion(self):
        model_path = pathlib.Path("./tests/data/meshes.xml")
        model_name = model_path.stem
        asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model_path, self.tmpDir())
        stage = Usd.Stage.Open(asset.path)
        self.assertIsValidUsd(stage)

        # Test STL mesh conversion
        stl_mesh_prim: Usd.Prim = stage.GetPrimAtPath(f"/{model_name}/Geometry/body1/StlBox")
        self.assertTrue(stl_mesh_prim)
        # meshes are references to the geometry library layer
        self.assertTrue(stl_mesh_prim.HasAuthoredReferences())
        usd_mesh_stl = UsdGeom.Mesh(stl_mesh_prim)
        self.assertTrue(usd_mesh_stl.GetPointsAttr().HasAuthoredValue())
        self.assertTrue(usd_mesh_stl.GetFaceVertexCountsAttr().HasAuthoredValue())
        self.assertTrue(usd_mesh_stl.GetFaceVertexIndicesAttr().HasAuthoredValue())
        # The sample box.stl has normals and they are authored as a primvar
        self.assertFalse(usd_mesh_stl.GetNormalsAttr().HasAuthoredValue())
        normals_primvar: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh_stl).GetPrimvar("normals")
        self.assertTrue(normals_primvar.IsDefined())
        self.assertTrue(normals_primvar.HasAuthoredValue())
        self.assertTrue(normals_primvar.GetIndicesAttr().HasAuthoredValue())

        # Test OBJ mesh conversion
        obj_mesh_prim: Usd.Prim = stage.GetPrimAtPath(f"/{model_name}/Geometry/body1/body2/ObjBox")
        self.assertTrue(obj_mesh_prim)
        # meshes are references to the geometry library layer
        self.assertTrue(obj_mesh_prim.HasAuthoredReferences())
        usd_mesh_obj = UsdGeom.Mesh(obj_mesh_prim)
        self.assertEqual(len(usd_mesh_obj.GetPointsAttr().Get()), 8)
        face_vertex_counts = usd_mesh_obj.GetFaceVertexCountsAttr().Get()
        self.assertEqual(len(face_vertex_counts), 6)
        self.assertTrue(all(c == 4 for c in face_vertex_counts))
        face_vertex_indices = usd_mesh_obj.GetFaceVertexIndicesAttr().Get()
        self.assertEqual(len(face_vertex_indices), 24)

        # The sample box.obj has normals and UVs
        normals_primvar: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh_obj).GetPrimvar("normals")
        self.assertTrue(normals_primvar.IsDefined())
        self.assertEqual(len(normals_primvar.GetAttr().Get()), 6)
        self.assertEqual(len(normals_primvar.GetIndicesAttr().Get()), 24)
        uvs_primvar: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh_obj).GetPrimvar("st")
        self.assertTrue(uvs_primvar.IsDefined())
        self.assertEqual(len(uvs_primvar.GetAttr().Get()), 4)
        self.assertEqual(len(uvs_primvar.GetIndicesAttr().Get()), 24)

        # Test mesh conversion with no name
        mesh_prim: Usd.Prim = stage.GetPrimAtPath(f"/{model_name}/Geometry/body1/body2/box")
        self.assertTrue(mesh_prim)
        # meshes are references to the geometry library layer
        self.assertTrue(mesh_prim.HasAuthoredReferences())
        usd_mesh = UsdGeom.Mesh(mesh_prim)
        self.assertEqual(len(usd_mesh.GetPointsAttr().Get()), 8)
        face_vertex_counts = usd_mesh.GetFaceVertexCountsAttr().Get()
        self.assertEqual(len(face_vertex_counts), 6)
        self.assertTrue(all(c == 4 for c in face_vertex_counts))
        face_vertex_indices = usd_mesh.GetFaceVertexIndicesAttr().Get()
        self.assertEqual(len(face_vertex_indices), 24)

        # The sample box.obj has normals and UVs
        normals_primvar: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh).GetPrimvar("normals")
        self.assertTrue(normals_primvar.IsDefined())
        self.assertEqual(len(normals_primvar.GetAttr().Get()), 6)
        self.assertEqual(len(normals_primvar.GetIndicesAttr().Get()), 24)
        uvs_primvar: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh).GetPrimvar("st")
        self.assertTrue(uvs_primvar.IsDefined())
        self.assertEqual(len(uvs_primvar.GetAttr().Get()), 4)
        self.assertEqual(len(uvs_primvar.GetIndicesAttr().Get()), 24)

    def test_attach_mesh_conversion(self):
        model_path = pathlib.Path("./tests/data/attach_scene.xml")
        model_name = model_path.stem
        asset: Sdf.AssetPath = mujoco_usd_converter.Converter().convert(model_path, self.tmpDir())
        stage = Usd.Stage.Open(asset.path)
        self.assertIsValidUsd(stage)

        # Test mesh conversion
        mesh_prim: Usd.Prim = stage.GetPrimAtPath(f"/{model_name}/Geometry/mount/robot_base/robot_child/robot_box")
        self.assertTrue(mesh_prim)

        # Check for the textured material binding
        material_binding = UsdShade.MaterialBindingAPI(mesh_prim)
        self.assertTrue(material_binding)
        self.assertTrue(material_binding.GetDirectBindingRel())
        self.assertEqual(len(material_binding.GetDirectBindingRel().GetTargets()), 1)
        bound_material = material_binding.GetDirectBindingRel().GetTargets()[0]
        material = UsdShade.Material(stage.GetPrimAtPath(bound_material))
        self.assertTrue(material)
        self.assertEqual(material.GetPrim().GetName(), "robot_textured_material")

        # Test for the plane (from the scene)
        plane_prim: Usd.Prim = stage.GetPrimAtPath(f"/{model_name}/Geometry/Plane")
        self.assertTrue(plane_prim)

    def test_unreadable_obj(self):
        # MuJoCo only reads mesh files when compiling, so an OBJ path that exists but cannot be read reaches the OBJ loader
        model_dir = pathlib.Path(self.tmpDir())
        (model_dir / "unreadable.obj").mkdir()
        model_path = model_dir / "unreadable_obj.xml"
        model_path.write_text(
            """<mujoco model="unreadable_obj">
    <asset>
        <mesh name="Unreadable" file="unreadable.obj"/>
    </asset>
    <worldbody>
        <body name="body">
            <geom type="mesh" mesh="Unreadable"/>
        </body>
    </worldbody>
</mujoco>
"""
        )
        with (
            self.assertRaisesRegex(Tf.ErrorException, r'Invalid input_path: ".*unreadable\.obj" could not be parsed\.'),
            usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning),
        ):
            mujoco_usd_converter.Converter().convert(model_path, model_dir / "usd")
