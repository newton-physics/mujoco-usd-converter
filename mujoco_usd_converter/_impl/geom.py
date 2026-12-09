# SPDX-FileCopyrightText: Copyright (c) 2025 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import math
from itertools import product

import mujoco
import numpy as np
import usdex.core
from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from .data import ConversionData, Tokens
from .numpy import convert_color, convert_quatf, convert_vec3d
from .utils import get_fromto_vectors, set_purpose, set_schema_attribute, set_transform

__all__ = ["convert_geom", "get_geom_name"]


def solref_to_stiffness_damping(solref) -> tuple[float, float]:
    """Convert MuJoCo solref (timeconst, dampratio) to Newton stiffness and damping."""
    timeconst = float(solref[0])
    dampratio = float(solref[1])
    if timeconst < 0.0 and dampratio < 0.0:
        return -timeconst, -dampratio
    if timeconst <= 0.0 or dampratio <= 0.0:
        return float("-inf"), float("-inf")
    return 1.0 / (timeconst * timeconst * dampratio * dampratio), 2.0 / timeconst


def get_geom_name(geom: mujoco.MjsGeom) -> str:
    if geom.name:
        return geom.name

    if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
        return geom.meshname or UsdGeom.Tokens.Mesh
    elif geom.type == mujoco.mjtGeom.mjGEOM_PLANE:
        return UsdGeom.Tokens.Plane
    elif geom.type == mujoco.mjtGeom.mjGEOM_SPHERE:
        return UsdGeom.Tokens.Sphere
    elif geom.type == mujoco.mjtGeom.mjGEOM_BOX:
        return "Box"  # USD uses Cube
    elif geom.type == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return UsdGeom.Tokens.Cylinder
    elif geom.type == mujoco.mjtGeom.mjGEOM_CAPSULE:
        return UsdGeom.Tokens.Capsule
    elif geom.type == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
        return "Ellipsoid"
    elif geom.type == mujoco.mjtGeom.mjGEOM_HFIELD:
        return "HField"
    elif geom.type == mujoco.mjtGeom.mjGEOM_SDF:
        return "SDF"
    else:
        Tf.Warn(f"Unsupported or unknown geom type {geom.type}")
        return ""


def convert_geom(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Gprim:
    source_name = get_geom_name(geom)
    if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
        geom_prim = convert_mesh(parent, name, geom, data)
    elif geom.type == mujoco.mjtGeom.mjGEOM_PLANE:
        geom_prim = convert_plane(parent, name, geom, data)
    elif geom.type == mujoco.mjtGeom.mjGEOM_SPHERE:
        geom_prim = convert_sphere(parent, name, geom, data)
    elif geom.type == mujoco.mjtGeom.mjGEOM_BOX:
        geom_prim = convert_box(parent, name, geom, data)
    elif geom.type == mujoco.mjtGeom.mjGEOM_CYLINDER:
        geom_prim = convert_cylinder(parent, name, geom, data)
    elif geom.type == mujoco.mjtGeom.mjGEOM_CAPSULE:
        geom_prim = convert_capsule(parent, name, geom, data)
    else:
        Tf.Warn(f"Unsupported or unknown geom type {geom.type} for geom '{source_name}'")
        return Usd.Prim()

    # FUTURE: specialize from class (asset: spot (type, group, scale, pos), shadow_hand (type, material, group, scale), barkour (rgba))

    set_purpose(geom_prim, geom.group)
    if source_name and geom_prim.GetPrim().GetName() != source_name:
        usdex.core.setDisplayName(geom_prim.GetPrim(), source_name)

    if geom.material:
        bind_material(geom_prim, geom.material, data)

    # Always set color and opacity primvars
    color, opacity = convert_color(geom.rgba)
    usdex.core.Vec3fPrimvarData(UsdGeom.Tokens.constant, Vt.Vec3fArray([color])).setPrimvar(geom_prim.CreateDisplayColorPrimvar())
    usdex.core.FloatPrimvarData(UsdGeom.Tokens.constant, Vt.FloatArray([opacity])).setPrimvar(geom_prim.CreateDisplayOpacityPrimvar())

    if not isinstance(geom, mujoco.MjsSite):
        apply_physics(geom_prim.GetPrim(), geom, data)

    return geom_prim


def convert_mesh(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Mesh:
    ref_mesh: Usd.Prim = data.references[Tokens.Geometry].get(geom.meshname)
    if not ref_mesh:
        Tf.RaiseRuntimeError(f"Mesh '{geom.meshname}' not found in Geometry Library {data.libraries[Tokens.Geometry].GetRootLayer().identifier}")
    prim = usdex.core.defineReference(parent, ref_mesh, name)
    # the reference mesh may have an invalid source name, and thus a display name
    # however, the prim name may already be valid and override this, in which case
    # we need to block the referenced display name
    if prim.GetPrim().GetName() != ref_mesh.GetPrim().GetName():
        usdex.core.blockDisplayName(prim.GetPrim())
    set_transform(prim, geom, data.spec)
    return UsdGeom.Mesh(prim)


def convert_plane(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Plane:
    half_width = geom.size[0]
    half_length = geom.size[1]
    # special case for infinite plane in MuJoCo, we need to set a reasonable width and length for USD
    # note that for UsdPhysics the plane is treated as infinite regardless, this is just for visualization
    if half_width == 0:
        half_width = UsdGeom.GetStageMetersPerUnit(parent.GetStage()) * 10
    if half_length == 0:
        half_length = UsdGeom.GetStageMetersPerUnit(parent.GetStage()) * 10
    plane: UsdGeom.Plane = usdex.core.definePlane(parent, name, half_width * 2, half_length * 2, UsdGeom.Tokens.z)
    set_transform(plane, geom, data.spec)
    return plane


def get_model_geom_id(geom: mujoco.MjsGeom, data: ConversionData) -> int:
    if geom.name:
        return data.model.geom(geom.name).id

    # If no geom name is specified, the target geom is searched for within the parent body.
    parent_body = geom.parent
    if not parent_body.name:
        # MjsGeom.id is only assigned by compiling the spec in place, which the converter avoids.
        # A geom's position in the spec is the id the compiler assigns it, so report that instead.
        geom_index = next((i for i, g in enumerate(data.spec.geoms) if g is geom), None)
        Tf.Warn(f"Parent body name not found (geom id: {geom_index})")
        return None

    for i in range(data.model.ngeom):
        body_id = data.model.geom_bodyid[i]
        body_name = data.model.body(body_id).name
        if body_name == parent_body.name and data.model.geom(i).type[0] == geom.type:
            return data.model.geom(i).id

    return None


def get_mesh_fitting(geom: mujoco.MjsGeom, data: ConversionData) -> tuple[Gf.Vec3d, Gf.Vec3d, Gf.Quatf]:
    if not hasattr(geom, "meshname") or not geom.meshname:
        return None, None, None

    try:
        data.get_model()
    except Exception as e:
        Tf.RaiseRuntimeError(f"Failed to compile model: {e}")

    geom_id = get_model_geom_id(geom, data)
    if geom_id is None:
        return None, None, None

    size = convert_vec3d(data.model.geom(geom_id).size)
    pos = convert_vec3d(data.model.geom(geom_id).pos)
    orient = convert_quatf(data.model.geom(geom_id).quat)

    return size, pos, orient


def convert_sphere(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Sphere:
    size, pos, orient = get_mesh_fitting(geom, data)
    radius = size[0] if size else geom.size[0]
    sphere: UsdGeom.Sphere = usdex.core.defineSphere(parent, name, radius)

    if size:
        usdex.core.setLocalTransform(sphere.GetPrim(), pos, orient, Gf.Vec3f(1.0))
    else:
        set_transform(sphere, geom, data.spec)

    return sphere


def convert_box(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Cube:
    cube: UsdGeom.Cube = usdex.core.defineCube(parent, name, size=2)

    size, pos, orient = get_mesh_fitting(geom, data)
    if size:
        scale = Gf.Vec3f(size[0], size[1], size[2])
        usdex.core.setLocalTransform(cube.GetPrim(), pos, orient, scale)
    else:
        start, end = get_fromto_vectors(geom)
        if start is not None and end is not None:
            width = length = geom.size[0]
            height = (end - start).GetLength() / 2.0
        else:
            width = geom.size[0]
            length = geom.size[1]
            height = geom.size[2]
        # this is an extra scale to deform the cube into a prism
        scale_op = cube.AddScaleOp()
        scale_op.Set(Gf.Vec3f(width, length, height))
        set_transform(cube, geom, data.spec)

    return cube


def convert_cylinder(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Cylinder:
    size, pos, orient = get_mesh_fitting(geom, data)
    if size:
        radius = size[0]
        height = size[1] * 2.0
    else:
        radius = geom.size[0]
        start, end = get_fromto_vectors(geom)
        if start is not None and end is not None:  # noqa: SIM108
            height = (end - start).GetLength()
        else:
            height = geom.size[1] * 2

    cylinder: UsdGeom.Cylinder = usdex.core.defineCylinder(parent, name, radius, height, UsdGeom.Tokens.z)

    if size:
        usdex.core.setLocalTransform(cylinder.GetPrim(), pos, orient, Gf.Vec3f(1.0))
    else:
        set_transform(cylinder, geom, data.spec)

    return cylinder


def convert_capsule(parent: Usd.Prim, name: str, geom: mujoco.MjsGeom, data: ConversionData) -> UsdGeom.Capsule:
    size, pos, orient = get_mesh_fitting(geom, data)
    if size:
        radius = size[0]
        height = size[1] * 2.0
    else:
        radius = geom.size[0]
        start, end = get_fromto_vectors(geom)
        if start is not None and end is not None:  # noqa: SIM108
            height = (end - start).GetLength()
        else:
            height = geom.size[1] * 2

    capsule: UsdGeom.Capsule = usdex.core.defineCapsule(parent, name, radius, height, UsdGeom.Tokens.z)

    if size:
        usdex.core.setLocalTransform(capsule.GetPrim(), pos, orient, Gf.Vec3f(1.0))
    else:
        set_transform(capsule, geom, data.spec)

    return capsule


def bind_material(geom_prim: Usd.Prim, name: str, data: ConversionData):
    local_materials = data.content[Tokens.Materials].GetDefaultPrim().GetChild(Tokens.Materials)
    ref_material: Usd.Prim = data.references[Tokens.Materials].get(name)
    if not ref_material:
        Tf.RaiseRuntimeError(f"Material '{name}' not found in Material Library {data.libraries[Tokens.Materials].GetRootLayer().identifier}")
    material_prim = UsdShade.Material(local_materials.GetChild(ref_material.GetName()))
    if not material_prim:
        material_prim = UsdShade.Material(usdex.core.defineReference(local_materials, ref_material, ref_material.GetName()))

    # Check if geom_prim is not a USD mesh type
    prim = geom_prim.GetPrim()
    if not prim.IsA(UsdGeom.Mesh):
        # Check if material_prim's diffuseColor is bound to a texture
        has_diffuse_texture = False
        shader = usdex.core.computeEffectivePreviewSurfaceShader(material_prim)
        if shader:
            diffuse_input = shader.GetInput("diffuseColor")
            if diffuse_input:
                value_attrs = diffuse_input.GetValueProducingAttributes()
                for attr in value_attrs:
                    source_prim = attr.GetPrim()
                    if source_prim and source_prim.GetTypeName() == "Shader":
                        shader_type = source_prim.GetAttribute("info:id").Get()
                        if shader_type == "UsdUVTexture":
                            has_diffuse_texture = True
                            break

        if has_diffuse_texture:
            Tf.Warn(
                f"Binding a textured Material '{material_prim.GetPath()}' to a {prim.GetTypeName()} Prim ('{prim.GetPath()}') "
                "will discard textures at render time."
            )

    geom_over = data.content[Tokens.Materials].OverridePrim(geom_prim.GetPath())
    usdex.core.bindMaterial(geom_over, material_prim)


def apply_physics(geom_prim: Usd.Prim, geom: mujoco.MjsGeom, data: ConversionData):
    # most geom are colliders
    is_collider = True

    # Tendons target non-collision geoms by name, so keep a mujoco name to USD path mapping
    if geom.name:
        data.geom_targets[geom.name] = geom_prim.GetPath()

    # exclude visual geom from physics; any mass they carry is baked onto the body instead
    if geom.contype == 0 and geom.conaffinity == 0:
        is_collider = False

    if not is_collider:
        # this is a purely visual geom, so we skip physics authoring
        # but we still need to set the group attribute
        geom_prim.ApplyAPI("MjcImageableAPI")
        set_schema_attribute(geom_prim, "mjc:group", geom.group)
        return

    geom_over: Usd.Prim = data.content[Tokens.Physics].OverridePrim(geom_prim.GetPrim().GetPath())

    UsdPhysics.CollisionAPI.Apply(geom_over)

    geom_over.ApplyAPI("NewtonCollisionAPI")
    geom_over.ApplyAPI("MjcCollisionAPI")

    # Set NewtonCollisionAPI attributes
    set_schema_attribute(geom_over, "newton:contactMargin", geom.margin)
    set_schema_attribute(geom_over, "newton:contactGap", geom.gap)

    # Set all MjcCollisionAPI attributes
    set_schema_attribute(geom_over, "mjc:condim", geom.condim)
    set_schema_attribute(geom_over, "mjc:group", geom.group)
    set_schema_attribute(geom_over, "mjc:priority", geom.priority)
    set_schema_attribute(geom_over, "mjc:solimp", list(geom.solimp))
    # Always author mjc:solref since the conversion to ke/kd can be lossy
    # solref compatible runtimes should prefer mjc:solref on the shape
    # rather than falling through to material-level ke/kd.
    geom_over.GetAttribute("mjc:solref").Set(list(geom.solref))

    if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
        mesh_collider: UsdPhysics.MeshCollisionAPI = UsdPhysics.MeshCollisionAPI.Apply(geom_over)
        mesh_collider.CreateApproximationAttr().Set(UsdPhysics.Tokens.convexHull)
        geom_over.ApplyAPI("NewtonMeshCollisionAPI")
        # Convex inertia is implied by the convexHull approximation and shell by newton:massModel.
        # Legacy and exact have no equivalent, and without mjc:inertia MuJoCo's USD decoder would
        # infer convex, so author them even when legacy matches the schema default.
        inertia = get_inertia_token(geom, data)
        if inertia == "shell":
            geom_over.ApplyAPI("NewtonMassAPI")
            set_schema_attribute(geom_over, "newton:massModel", "shell")
        elif inertia in ("legacy", "exact"):
            geom_over.ApplyAPI("MjcMeshCollisionAPI")
            geom_over.GetAttribute("mjc:inertia").Set(inertia)
        if maxhullvert := get_maxhullvert(geom, data):
            set_schema_attribute(geom_over, "newton:maxHullVertices", maxhullvert)
    else:
        if geom.typeinertia == mujoco.mjtGeomInertia.mjINERTIA_SHELL:
            geom_over.ApplyAPI("NewtonMassAPI")
            set_schema_attribute(geom_over, "newton:massModel", "shell")

    if not np.isnan(geom.mass):
        geom_mass: UsdPhysics.MassAPI = UsdPhysics.MassAPI.Apply(geom_over)
        geom_mass.CreateMassAttr().Set(geom.mass)
    else:
        # Only author density when mass is unspecified. Per MJCF docs:
        # "If [mass] is specified, the density attribute is ignored."
        # When mass IS specified, MuJoCo back-computes density from mass,
        # so geom.density is non-zero but not an independent opinion.
        # A zero density is authored like a zero mass: UsdPhysics reads either as unspecified,
        # but MuJoCo's USD decoder keeps the geom massless.
        geom_mass: UsdPhysics.MassAPI = UsdPhysics.MassAPI.Apply(geom_over)
        geom_mass.CreateDensityAttr().Set(geom.density)

    physics_material: UsdPhysics.MaterialAPI = acquire_physics_material(geom, data)
    if physics_material:
        usdex.core.bindPhysicsMaterial(geom_over, physics_material)

    # FUTURE: collision filtering


_MATERIAL_TOLERANCE = 1e-6
_MATERIAL_BUCKET_SIZE = 4 * _MATERIAL_TOLERANCE


def _material_bucket(value: float) -> int | float:
    # At this magnitude adjacent floats are already more than the tolerance apart.
    if not math.isfinite(value) or abs(value) >= 1e10:
        return value
    return math.floor(value / _MATERIAL_BUCKET_SIZE)


def _material_bucket_range(value: float) -> range | tuple[float]:
    if not math.isfinite(value) or abs(value) >= 1e10:
        return (value,)
    return range(
        math.floor((value - _MATERIAL_TOLERANCE) / _MATERIAL_BUCKET_SIZE),
        math.floor((value + _MATERIAL_TOLERANCE) / _MATERIAL_BUCKET_SIZE) + 1,
    )


class _PhysicsMaterialIndex:
    """Index materials in their stage's child order for tolerance-based matching."""

    def __init__(self, scope: Usd.Prim):
        self.entries: list[tuple[tuple[float, ...], UsdShade.Material]] = []
        self.buckets: dict[tuple[int | float, ...], list[int]] = {}
        # Only cache queries after checking earlier materials. This preserves the
        # first match and also recognizes an identical pre-USD-rounding input.
        self.exact: dict[tuple[float, ...], int] = {}
        for child in scope.GetChildren():
            if child.HasAPI(UsdPhysics.MaterialAPI):
                self.add(UsdShade.Material(child))

    def add(self, material: UsdShade.Material, source: tuple[float, ...] | None = None) -> None:
        values = hash_physics_material(UsdPhysics.MaterialAPI(material.GetPrim()))
        index = len(self.entries)
        self.entries.append((values, material))
        if not any(math.isnan(value) for value in values):
            key = tuple(_material_bucket(value) for value in values)
            self.buckets.setdefault(key, []).append(index)
        if source is not None and not any(math.isnan(value) for value in source):
            self.exact[source] = index

    def find(self, values: tuple[float, ...]) -> UsdShade.Material | None:
        if any(math.isnan(value) for value in values):
            return None
        if (index := self.exact.get(values)) is not None:
            return self.entries[index][1]

        first = len(self.entries)
        for key in product(*(_material_bucket_range(value) for value in values)):
            for index in self.buckets.get(key, ()):
                if index < first and _material_hash_close(values, self.entries[index][0]):
                    first = index
        return self.entries[first][1] if first < len(self.entries) else None


def acquire_physics_material(geom: mujoco.MjsGeom, data: ConversionData) -> UsdShade.Material:
    sliding_friction = geom.friction[0]
    torsional_friction = geom.friction[1]
    rolling_friction = geom.friction[2]
    ke, kd = solref_to_stiffness_damping(geom.solref)
    material_hash = (sliding_friction, torsional_friction, rolling_friction, ke, kd)

    physics_scope = data.content[Tokens.Physics].GetDefaultPrim().GetChild(Tokens.Physics)
    if data.physics_material_index is None:
        data.physics_material_index = _PhysicsMaterialIndex(physics_scope)
    index = data.physics_material_index
    if material := index.find(material_hash):
        return material

    material = create_physics_material(physics_scope, geom, data)
    index.add(material, material_hash)
    return material


def create_physics_material(physics_materials: Usd.Prim, geom: mujoco.MjsGeom, data: ConversionData) -> UsdShade.Material:
    sliding_friction = geom.friction[0]
    torsional_friction = geom.friction[1]
    rolling_friction = geom.friction[2]
    ke, kd = solref_to_stiffness_damping(geom.solref)

    name = data.name_cache.getPrimName(physics_materials, "PhysicsMaterial")
    # MuJoCo has a single sliding friction coefficient, applied whether a contact is stuck or
    # slipping, so both UsdPhysics coefficients take it. Leaving physics:staticFriction unauthored
    # would not leave it unspecified: its schema fallback is 0.0, which no MuJoCo model means.
    material: UsdShade.Material = usdex.core.definePhysicsMaterial(
        physics_materials,
        name,
        dynamicFriction=sliding_friction,
        staticFriction=sliding_friction,
    )

    material.GetPrim().ApplyAPI("NewtonMaterialAPI")
    set_schema_attribute(material.GetPrim(), "newton:torsionalFriction", torsional_friction)
    set_schema_attribute(material.GetPrim(), "newton:rollingFriction", rolling_friction)
    set_schema_attribute(material.GetPrim(), "newton:contactStiffness", ke)
    set_schema_attribute(material.GetPrim(), "newton:contactDamping", kd)

    return material


def hash_physics_material(material: UsdPhysics.MaterialAPI) -> tuple[float, ...]:
    sliding_friction = material.GetDynamicFrictionAttr().Get()
    torsional_friction = material.GetPrim().GetAttribute("newton:torsionalFriction").Get()
    rolling_friction = material.GetPrim().GetAttribute("newton:rollingFriction").Get()
    ke = material.GetPrim().GetAttribute("newton:contactStiffness").Get()
    kd = material.GetPrim().GetAttribute("newton:contactDamping").Get()
    return (sliding_friction, torsional_friction, rolling_friction, ke, kd)


def _material_hash_close(a: tuple[float, ...], b: tuple[float, ...], tol: float = _MATERIAL_TOLERANCE) -> bool:
    return len(a) == len(b) and all(x == y or abs(x - y) < tol for x, y in zip(a, b))


def get_inertia_token(geom: mujoco.MjsGeom, data: ConversionData) -> str:
    if geom.type != mujoco.mjtGeom.mjGEOM_MESH or not geom.meshname:
        return None

    # Find the mesh by name
    mesh = data.spec.mesh(geom.meshname)
    if not mesh:
        return None

    if mesh.inertia == mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT:
        return "exact"
    elif mesh.inertia == mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX:
        return "convex"
    elif mesh.inertia == mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL:
        return "shell"
    else:
        return "legacy"


def get_maxhullvert(geom: mujoco.MjsGeom, data: ConversionData) -> int:
    if geom.type != mujoco.mjtGeom.mjGEOM_MESH or not geom.meshname:
        return None

    # Find the mesh by name
    mesh = data.spec.mesh(geom.meshname)
    if not mesh:
        return None

    return mesh.maxhullvert if mesh.maxhullvert != -1 else None
