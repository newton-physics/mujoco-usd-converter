# SPDX-FileCopyrightText: Copyright (c) 2025-2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import pathlib
from dataclasses import replace

import mujoco
import numpy as np
import stl
import tinyobjloader
import usdex.core
from pxr import Gf, Tf, Usd, UsdGeom, Vt

from .data import ConversionData, Tokens
from .ellipsoid import tessellate_unit_ellipsoid
from .numpy import convert_quatf, convert_vec3d, convert_vec3f, convert_vec3f_array

__all__ = ["convert_meshes"]


def convert_meshes(data: ConversionData):
    has_ellipsoids = any(geom.type == mujoco.mjtGeom.mjGEOM_ELLIPSOID for geom in [*data.spec.geoms, *data.spec.sites])
    if not len(data.spec.meshes) and not has_ellipsoids:
        return

    # discardvisual removes visual-only meshes from the compiled model, so read them from
    # a separate compile. The physics model still honors discardvisual and compiles on demand.
    if data.spec.compiler.discardvisual and any(not mesh.file for mesh in data.spec.meshes):
        visual_spec = data.spec.copy()
        visual_spec.compiler.discardvisual = False
        data = replace(data, model=visual_spec.compile())

    data.libraries[Tokens.Geometry] = usdex.core.addAssetLibrary(data.content[Tokens.Contents], Tokens.Geometry, format="usdc")
    data.references[Tokens.Geometry] = {}

    geo_scope = data.libraries[Tokens.Geometry].GetDefaultPrim()
    source_names = [get_mesh_name(x) for x in data.spec.meshes]
    safe_names = data.name_cache.getPrimNames(geo_scope, source_names)
    for mesh, source_name, safe_name in zip(data.spec.meshes, source_names, safe_names):
        mesh_prim: Usd.Prim = usdex.core.defineXform(geo_scope, safe_name).GetPrim()
        data.references[Tokens.Geometry][source_name] = mesh_prim
        # FUTURE: specialize from class
        if source_name != safe_name:
            usdex.core.setDisplayName(mesh_prim, source_name)
        convert_mesh(mesh_prim, mesh, data)

    if has_ellipsoids:
        data.references[Tokens.Ellipsoid] = {Tokens.Ellipsoid: define_ellipsoid(geo_scope, data).GetPrim()}

    usdex.core.saveStage(data.libraries[Tokens.Geometry], comment=f"Mesh Library for {data.spec.modelname}. {data.comment}")


def get_mesh_name(mesh: mujoco.MjsMesh) -> str:
    if mesh.name:
        return mesh.name
    elif mesh.file:
        return pathlib.Path(mesh.file).stem
    else:
        return f"Mesh_{mesh.id}"


def convert_mesh(prim: Usd.Prim, mesh: mujoco.MjsMesh, data: ConversionData):
    if not mesh.file:
        convert_inline_mesh(prim, mesh, data)
        return

    mesh_file = pathlib.Path(data.spec.modelfiledir) / pathlib.Path(mesh.compiler.meshdir) / pathlib.Path(mesh.file)
    if not mesh_file.exists():
        raise Tf.RaiseRuntimeError(f"Mesh {mesh.name} file {mesh_file} does not exist")

    if mesh.content_type == "model/stl" or mesh_file.suffix.lower() == ".stl":
        mesh_prim = convert_stl(prim, mesh_file)
    elif mesh.content_type == "model/obj" or mesh_file.suffix.lower() == ".obj":
        mesh_prim = convert_obj(prim, mesh_file)
    else:
        raise Tf.RaiseRuntimeError(
            f"Mesh {mesh.name} from file {mesh_file} has unsupported content_type {mesh.content_type} or extension {mesh_file.suffix}"
        )

    set_mesh_transform(mesh_prim, mesh)


def define_ellipsoid(geo_scope: Usd.Prim, data: ConversionData) -> UsdGeom.Mesh:
    points, normals, faces = tessellate_unit_ellipsoid()
    return usdex.core.definePolyMesh(
        geo_scope,
        data.name_cache.getPrimName(geo_scope, Tokens.Ellipsoid),
        Vt.IntArray(len(faces), 3),
        Vt.IntArray.FromNumpy(faces.reshape(-1).astype(np.int32)),
        convert_vec3f_array(points.astype(np.float32)),
        usdex.core.Vec3fPrimvarData(UsdGeom.Tokens.vertex, convert_vec3f_array(normals.astype(np.float32))),
    )


def convert_inline_mesh(prim: Usd.Prim, mesh: mujoco.MjsMesh, data: ConversionData) -> UsdGeom.Mesh:
    model = data.get_model()
    mesh_id = model.mesh(mesh.name).id
    vertex_start = model.mesh_vertadr[mesh_id]
    face_start = model.mesh_faceadr[mesh_id]
    faces = slice(face_start, face_start + model.mesh_facenum[mesh_id])

    # Compiled vertices and normals are in the mesh's principal-inertia frame. Restore the
    # compiled pose: reference pose and scale are already included and must not be applied again.
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, model.mesh_quat[mesh_id])
    rotation = rotation.reshape(3, 3)
    used_vertices, face_vertex_indices = np.unique(model.mesh_face[faces].reshape(-1), return_inverse=True)
    vertices = model.mesh_vert[vertex_start : vertex_start + model.mesh_vertnum[mesh_id]][used_vertices]
    points = vertices @ rotation.T + model.mesh_pos[mesh_id]

    normals = None
    if len(mesh.usernormal):
        normal_start = model.mesh_normaladr[mesh_id]
        normal_values = model.mesh_normal[normal_start : normal_start + model.mesh_normalnum[mesh_id]] @ rotation.T
        normals = usdex.core.Vec3fPrimvarData(
            UsdGeom.Tokens.faceVarying,
            Vt.Vec3fArray.FromNumpy(normal_values.astype(np.float32)),
            Vt.IntArray.FromNumpy(model.mesh_facenormal[faces].reshape(-1)),
        )
        normals.index()

    uvs = None
    texcoord_start = model.mesh_texcoordadr[mesh_id]
    if texcoord_start >= 0:
        texcoords = model.mesh_texcoord[texcoord_start : texcoord_start + model.mesh_texcoordnum[mesh_id]].copy()
        texcoords[:, 1] = 1 - texcoords[:, 1]
        uvs = usdex.core.Vec2fPrimvarData(
            UsdGeom.Tokens.faceVarying,
            Vt.Vec2fArray.FromNumpy(texcoords),
            Vt.IntArray.FromNumpy(model.mesh_facetexcoord[faces].reshape(-1)),
        )
        uvs.index()

    usd_mesh = usdex.core.definePolyMesh(
        prim,
        Vt.IntArray([3] * model.mesh_facenum[mesh_id]),
        Vt.IntArray.FromNumpy(face_vertex_indices.astype(np.int32)),
        Vt.Vec3fArray.FromNumpy(points.astype(np.float32)),
        normals,
        uvs,
    )
    if not usd_mesh:
        Tf.RaiseRuntimeError(f'Failed to convert inline mesh "{prim.GetPath()}"')
    return usd_mesh


def set_mesh_transform(usd_mesh: UsdGeom.Mesh, mesh: mujoco.MjsMesh) -> None:
    # MuJoCo maps source vertices into the mesh frame as scale * inverse(refquat) * (vertex - refpos)
    quat = np.asarray(mesh.refquat, dtype=np.float64)
    quat = quat / np.linalg.norm(quat)
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, quat)
    rotation = rotation.reshape(3, 3)
    refpos = np.asarray(mesh.refpos, dtype=np.float64)
    scale = np.asarray(mesh.scale, dtype=np.float64)

    # A USD transform scales before it rotates, so the scale must be re-expressed along the rotated axes.
    # When those are not aligned with the mesh axes, the combined transform has shear, which no USD transform
    # can represent, so the reference pose is baked into the points instead and only the scale is authored.
    rotated_scale = rotation @ np.diag(scale) @ rotation.T
    if np.allclose(rotated_scale, np.diag(np.diag(rotated_scale)), rtol=0, atol=1e-6 * np.abs(scale).max()):
        translation = -scale * (rotation.T @ refpos)
        orientation = convert_quatf(quat * np.array([1.0, -1.0, -1.0, -1.0]))
        usdex.core.setLocalTransform(usd_mesh, convert_vec3d(translation), orientation, convert_vec3f(np.diag(rotated_scale)))
    else:
        bake_reference_pose(usd_mesh, rotation, refpos)
        usdex.core.setLocalTransform(usd_mesh, Gf.Vec3d(0), Gf.Quatf.GetIdentity(), convert_vec3f(scale))


def bake_reference_pose(usd_mesh: UsdGeom.Mesh, rotation: np.ndarray, refpos: np.ndarray) -> None:
    # row vectors multiplied by the rotation matrix are rotated by its inverse
    points = (np.array(usd_mesh.GetPointsAttr().Get(), dtype=np.float64) - refpos) @ rotation
    points = Vt.Vec3fArray.FromNumpy(points.astype(np.float32))
    usd_mesh.GetPointsAttr().Set(points)
    usd_mesh.GetExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(points))

    normals: UsdGeom.Primvar = UsdGeom.PrimvarsAPI(usd_mesh).GetPrimvar(UsdGeom.Tokens.normals)
    if normals.HasAuthoredValue():
        values = np.array(normals.Get(), dtype=np.float64) @ rotation
        normals.Set(Vt.Vec3fArray.FromNumpy(values.astype(np.float32)))


def convert_stl(prim: Usd.Prim, input_path: pathlib.Path) -> UsdGeom.Mesh:
    stl_mesh = stl.Mesh.from_file(input_path, calculate_normals=False)

    points = usdex.core.Vec3fPrimvarData(UsdGeom.Tokens.vertex, convert_vec3f_array(stl_mesh.points))
    points.index()
    face_vertex_indices = points.indices()
    face_vertex_counts = [3] * stl_mesh.points.shape[0]

    normals = None
    if stl_mesh.normals.any():
        normals = usdex.core.Vec3fPrimvarData(UsdGeom.Tokens.uniform, convert_vec3f_array(stl_mesh.normals))
        normals.index()

    usd_mesh = usdex.core.definePolyMesh(
        prim.GetParent(),
        prim.GetName(),
        faceVertexCounts=Vt.IntArray(face_vertex_counts),
        faceVertexIndices=Vt.IntArray(face_vertex_indices),
        points=points.values(),
        normals=normals,
    )
    if not usd_mesh:
        Tf.RaiseRuntimeError(f'Failed to convert mesh "{prim.GetPath()}" from {input_path}')
    return usd_mesh


def convert_obj(prim: Usd.Prim, input_path: pathlib.Path) -> UsdGeom.Mesh:
    try:
        scene = tinyobjloader.load(input_path, triangulate=False)
    except tinyobjloader.LoadError as e:
        Tf.RaiseRuntimeError(f'Invalid input_path: "{input_path}" could not be parsed. {e}')

    shapes = scene.shapes
    if len(shapes) == 0:
        Tf.RaiseRuntimeError(f'Invalid input_path: "{input_path}" contains no meshes')
    elif len(shapes) > 1:
        Tf.Warn(f'"{input_path.name}" contains multiple meshes, only the first one will be converted')

    attrib = scene.attrib
    obj_mesh = shapes[0].mesh

    face_vertex_counts = Vt.IntArray.FromNumpy(np.asarray(obj_mesh.num_face_vertices, dtype=np.int32))
    vertex_indices_in_shape = np.asarray(obj_mesh.vertex_indices, dtype=np.int32)
    unique_vertex_indices = np.unique(vertex_indices_in_shape)
    face_vertex_indices = Vt.IntArray.FromNumpy(np.searchsorted(unique_vertex_indices, vertex_indices_in_shape))

    points = Vt.Vec3fArray.FromNumpy(attrib.vertices[unique_vertex_indices])

    normals = None
    if len(attrib.normals) > 0:
        normal_indices_in_shape = np.asarray(obj_mesh.normal_indices, dtype=np.int32)
        unique_normal_indices = np.unique(normal_indices_in_shape)

        normals_data = attrib.normals[unique_normal_indices]

        remapped_normal_indices = np.searchsorted(unique_normal_indices, normal_indices_in_shape)
        normals = usdex.core.Vec3fPrimvarData(
            UsdGeom.Tokens.faceVarying,
            Vt.Vec3fArray.FromNumpy(normals_data),
            Vt.IntArray.FromNumpy(remapped_normal_indices),
        )
        normals.index()  # re-index the normals to remove duplicates

    uvs = None
    if len(attrib.texcoords) > 0:
        texcoord_indices_in_shape = np.asarray(obj_mesh.texcoord_indices, dtype=np.int32)
        unique_texcoord_indices = np.unique(texcoord_indices_in_shape)

        uv_data = attrib.texcoords[unique_texcoord_indices]

        remapped_texcoord_indices = np.searchsorted(unique_texcoord_indices, texcoord_indices_in_shape)
        uvs = usdex.core.Vec2fPrimvarData(
            UsdGeom.Tokens.faceVarying,
            Vt.Vec2fArray.FromNumpy(uv_data),
            Vt.IntArray.FromNumpy(remapped_texcoord_indices),
        )
        uvs.index()  # re-index the uvs to remove duplicates

    usd_mesh = usdex.core.definePolyMesh(prim, face_vertex_counts, face_vertex_indices, points, normals, uvs)
    if not usd_mesh:
        Tf.RaiseRuntimeError(f'Failed to convert mesh "{prim.GetPath()}" from {input_path}')
    return usd_mesh
