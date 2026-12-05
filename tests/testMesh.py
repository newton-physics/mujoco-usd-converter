# SPDX-FileCopyrightText: Copyright (c) 2025-2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

import pathlib
from itertools import combinations

import numpy as np
import usdex.core
import usdex.test
from pxr import Sdf, Tf, Usd, UsdGeom, UsdShade

import mujoco_usd_converter
from tests.util.ConverterTestCase import ConverterTestCase


class TestMesh(ConverterTestCase):

    def test_inline_vertex_only_mesh(self):
        model_path = pathlib.Path(self.tmpDir()) / "inline.xml"
        vertices = "0 0 0  1 0 0  0 1 0  0 0 1"
        model_path.write_text(
            f"""
            <mujoco model="inline">
                <asset>
                    <mesh name="scaled" vertex="{vertices}" scale="2 3 4"/>
                    <mesh name="reflected" vertex="{vertices}" scale="-2 3 4"
                          refpos=".25 .5 .75" refquat=".7071067811865476 0 0 .7071067811865476"
                          normal="0 0 1  0 0 1  0 0 1  0 0 1"
                          texcoord="0 0  1 0  0 1  1 1"/>
                </asset>
                <worldbody>
                    <geom name="scaledGeom" type="mesh" mesh="scaled" pos="1 2 3"
                          quat=".7071067811865476 0 0 .7071067811865476"/>
                    <geom name="reflectedGeom" type="mesh" mesh="reflected" pos="-1 -2 -3"/>
                </worldbody>
            </mujoco>
            """,
            encoding="utf-8",
        )
        asset = mujoco_usd_converter.Converter().convert(model_path, self.tmpDir())
        stage = Usd.Stage.Open(asset.path)
        self.assertIsValidUsd(stage)

        expected_points = {
            "scaledGeom": {(1, 2, 3), (1, 4, 3), (-2, 2, 3), (1, 2, 7)},
            "reflectedGeom": {(0, -1.25, -6), (0, -4.25, -6), (-2, -1.25, -6), (0, -1.25, -2)},
        }
        expected_uvs = {(0, -1.25, -6): (0, 0), (0, -4.25, -6): (1, 0), (-2, -1.25, -6): (0, 1), (0, -1.25, -2): (1, 1)}
        for name, expected in expected_points.items():
            with self.subTest(geom=name):
                mesh = UsdGeom.Mesh(stage.GetPrimAtPath(f"/inline/Geometry/{name}"))
                self.assertTrue(mesh)
                world = np.array(mesh.ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
                points = np.array(mesh.GetPointsAttr().Get()) @ world[:3, :3] + world[3, :3]
                rounded = [tuple(round(float(value), 5) for value in point) for point in points]
                self.assertEqual(set(rounded), expected)

                counts = mesh.GetFaceVertexCountsAttr().Get()
                indices = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
                self.assertEqual(list(counts), [3, 3, 3, 3])
                actual_faces = {frozenset(rounded[index] for index in face) for face in indices}
                self.assertEqual(actual_faces, {frozenset(face) for face in combinations(expected, 3)})
                center = points.mean(axis=0)
                for face in indices:
                    triangle = points[face]
                    normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
                    self.assertGreater(np.dot(normal, triangle.mean(axis=0) - center), 0)

                if name == "reflectedGeom":
                    primvars = UsdGeom.PrimvarsAPI(mesh)
                    uvs = primvars.GetPrimvar("st").ComputeFlattened()
                    for index, uv in zip(indices.reshape(-1), uvs):
                        self.assertEqual(tuple(round(float(value), 5) for value in uv), expected_uvs[rounded[index]])
                    normals = np.array(primvars.GetPrimvar("normals").ComputeFlattened())
                    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
                    np.testing.assert_allclose(normals, np.tile([0, 0, 1], (len(normals), 1)), atol=1e-6)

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
        model_path = pathlib.Path("./tests/data/unreadable_obj.xml")
        with (
            self.assertRaisesRegex(Tf.ErrorException, r'Invalid input_path: ".*assets" could not be parsed\.'),
            usdex.test.ScopedDiagnosticChecker(self, [], level=usdex.core.DiagnosticsLevel.eWarning),
        ):
            mujoco_usd_converter.Converter().convert(model_path, self.tmpDir())
