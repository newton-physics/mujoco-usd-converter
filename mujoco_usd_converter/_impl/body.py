# SPDX-FileCopyrightText: Copyright (c) 2025 The Newton Developers
# SPDX-License-Identifier: Apache-2.0

import mujoco
import numpy as np
import usdex.core
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, Vt

from .camera import convert_cameras
from .data import ConversionData, Tokens
from .geom import convert_geom, get_geom_name
from .joint import convert_joints
from .numpy import convert_quatf, convert_vec3d
from .utils import set_schema_attribute, set_transform

__all__ = ["convert_bodies"]


def convert_bodies(data: ConversionData):
    geo_scope = data.content[Tokens.Geometry].GetDefaultPrim().GetChild(Tokens.Geometry).GetPrim()
    convert_body(parent=geo_scope, name=data.spec.modelname, body=data.spec.worldbody, data=data)


def requires_mass_bake(body: mujoco.MjsBody, data: ConversionData) -> bool:
    """Whether this body's mass depends on a geom whose contribution USD cannot accumulate.

    MuJoCo infers body mass from every geom in ``inertiagrouprange``, including non-colliding
    ones. USD accumulates only from enabled colliders, so such a body needs explicit mass.

    A collider that MuJoCo gives no mass needs it too, whether it is outside
    ``inertiagrouprange`` or massless. USD accumulates mass from every collider, and reads a
    zero mass or density as unspecified, inferring the collider's mass from its volume.

    Bodies whose mass comes solely from colliders that MuJoCo counts are left alone: their mass
    is described as the source expressed it, and baking would override an author's implicit intent.

    An attached model keeps its own compiler, while the PhysicsScene describes only the top
    level model's inertia settings. A body compiled with other settings is baked, including
    one with an explicit inertial, which those settings may ignore or bound.
    """
    compiler = body.compiler
    if has_own_inertia_settings(compiler, data.spec.compiler):
        return True
    if body.explicitinertial or compiler.inertiafromgeom == mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE:
        return False
    lower, upper = compiler.inertiagrouprange
    for geom in body.geoms:
        counted = lower <= geom.group <= upper
        if geom.contype != 0 or geom.conaffinity != 0:
            if not counted or is_massless(geom):
                return True  # a collider; USD accumulates mass that MuJoCo does not
        elif counted and not is_massless(geom):
            return True  # a visual; USD accumulates none of its mass
    return False


def is_massless(geom: mujoco.MjsGeom) -> bool:
    return geom.mass == 0.0 if not np.isnan(geom.mass) else geom.density == 0.0


def has_own_inertia_settings(compiler: mujoco.MjsCompiler, top_level: mujoco.MjsCompiler) -> bool:
    return (
        compiler.inertiafromgeom != top_level.inertiafromgeom
        or not np.array_equal(compiler.inertiagrouprange, top_level.inertiagrouprange)
        or compiler.boundmass != top_level.boundmass
        or compiler.boundinertia != top_level.boundinertia
        or compiler.balanceinertia != top_level.balanceinertia
    )


def get_model_body_id(body: mujoco.MjsBody, model: mujoco.MjModel, data: ConversionData) -> int | None:
    """Return the compiled body id for a spec body, or ``None`` if it cannot be located.

    The match is positional: ``MjSpec.bodies`` is the body tree flattened depth-first, which is
    the order the compiler assigns ids in. Composition happens before compilation and preserves
    that agreement -- ``attach`` splices the attached subtree into both orderings at the same
    point, and ``replicate`` expands into the spec as named clones.

    Name is not a usable key here: a body name is optional, so every unnamed body shares the
    empty name. Nor is ``MjsBody.id``, which is -1 until the spec itself is compiled, and this
    compiles a copy to leave the spec being converted untouched.
    """
    index = next((i for i, b in enumerate(data.spec.bodies) if b is body), None)
    if index is None or index >= model.nbody:
        return None
    return index


def bake_body_mass(body: mujoco.MjsBody, body_over: Usd.Prim, data: ConversionData) -> bool:
    """Author MuJoCo's compiled mass, centre of mass and inertia on the body prim.

    See :func:`requires_mass_bake` for when a body needs this. Returns whether they were authored,
    which they are not for a massless body or when the model cannot be compiled.
    """
    try:
        model = data.get_model()
    except Exception as e:
        Tf.Warn(f"Unable to compile the model to bake mass for body '{body.name}': {e}")
        return False

    body_id = get_model_body_id(body, model, data)
    if body_id is None:
        Tf.Warn(f"Unable to locate body '{body.name}' in the compiled model; mass not baked.")
        return False
    compiled = model.body(body_id)
    if compiled.mass[0] == 0.0:
        return False

    mass_api: UsdPhysics.MassAPI = UsdPhysics.MassAPI.Apply(body_over)
    mass_api.CreateMassAttr().Set(float(compiled.mass[0]))
    mass_api.CreateCenterOfMassAttr().Set(convert_vec3d(compiled.ipos))
    inertia = convert_vec3d(compiled.inertia)
    if inertia != Gf.Vec3f(0, 0, 0):
        mass_api.CreatePrincipalAxesAttr().Set(convert_quatf(compiled.iquat).GetNormalized())
        mass_api.CreateDiagonalInertiaAttr().Set(inertia)
    return True


def convert_body(parent: Usd.Prim, name: str, body: mujoco.MjsBody, data: ConversionData) -> UsdGeom.Xform:
    if body == data.spec.worldbody:
        # the worldbody is already converted as the default prim and
        # its children need to be nested under the geometry scope
        body_prim = parent
    else:
        body_xform = usdex.core.defineXform(parent, name)
        body_prim = body_xform.GetPrim()
        set_transform(body_xform, body, data.spec)
        # FUTURE: specialize from childclass (asset: spot, cassie)
        if name != body.name:
            usdex.core.setDisplayName(body_prim, body.name)

    safe_names = data.name_cache.getPrimNames(body_prim, [get_geom_name(x) for x in body.geoms])
    for geom, safe_name in zip(body.geoms, safe_names):
        convert_geom(parent=body_prim, name=safe_name, geom=geom, data=data)

    # sites are specialized geoms used as frame markers, so we convert them as guide Gprims
    safe_names = data.name_cache.getPrimNames(body_prim, [get_geom_name(x) for x in body.sites])
    for site, safe_name in zip(body.sites, safe_names):
        if site_prim := convert_geom(parent=body_prim, name=safe_name, geom=site, data=data):
            site_prim.GetPurposeAttr().Set(UsdGeom.Tokens.guide)
            site_over: Usd.Prim = data.content[Tokens.Physics].OverridePrim(site_prim.GetPath())
            data.references[Tokens.PhysicsSites][site.name] = site_over
            site_over.ApplyAPI("MjcSiteAPI")
            site_over.ApplyAPI("NewtonSiteAPI")
            set_schema_attribute(site_over, "mjc:group", site.group)

    convert_cameras(parent=body_prim, body=body, data=data)

    if body != data.spec.worldbody:
        body_over = data.content[Tokens.Physics].OverridePrim(body_prim.GetPath())
        data.references[Tokens.PhysicsBodies][body.name] = body_over
        rbd: UsdPhysics.RigidBodyAPI = UsdPhysics.RigidBodyAPI.Apply(body_over)
        # when the parent body is kinematic, the child body must also be kinematic
        if is_kinematic(body, body_over):
            rbd.CreateKinematicEnabledAttr().Set(True)

        # Store concept gaps as custom attributes
        if body.gravcomp != 0:
            body_over.CreateAttribute("mjc:body:gravcomp", Sdf.ValueTypeNames.Float, custom=True).Set(body.gravcomp)

        baked = requires_mass_bake(body, data) and bake_body_mass(body, body_over, data)
        if not baked and body.explicitinertial:
            mass_api: UsdPhysics.MassAPI = UsdPhysics.MassAPI.Apply(body_over)
            mass_api.CreateMassAttr().Set(body.mass)
            mass_api.CreateCenterOfMassAttr().Set(convert_vec3d(body.ipos))
            if np.isnan(body.fullinertia[0]):
                quat = convert_quatf(body.iquat).GetNormalized()
                inertia = convert_vec3d(body.inertia)
            else:
                quat, inertia = extract_inertia(body.fullinertia)
            # If the inertia is zero, don't set the principal axes or diagonal inertia
            # In MuJoCo this represents a body with no rotational inertia (typically a static base),
            # and in USD the mass alone is sufficient — the physics engine will handle it
            if inertia != Gf.Vec3f(0, 0, 0):
                # Decomposed path kept as fallback for apps that don't support newton:inertia
                mass_api.CreatePrincipalAxesAttr().Set(quat)
                mass_api.CreateDiagonalInertiaAttr().Set(inertia)
                if not np.isnan(body.fullinertia[0]):
                    body_over.ApplyAPI("NewtonMassAPI")
                    set_schema_attribute(body_over, "newton:inertia", Vt.DoubleArray.FromNumpy(body.fullinertia))

        convert_joints(parent=body_over, body=body, data=data)

    safe_names = data.name_cache.getPrimNames(body_prim, [get_body_name(x) for x in body.bodies])
    for child_body, safe_name in zip(body.bodies, safe_names):
        child_body_prim = convert_body(parent=body_prim, name=safe_name, body=child_body, data=data)
        if child_body_prim and body == data.spec.worldbody and has_articulated_descendants(child_body):
            child_body_over = data.content[Tokens.Physics].OverridePrim(child_body_prim.GetPath())
            UsdPhysics.ArticulationRootAPI.Apply(child_body_over)
            child_body_over.ApplyAPI("NewtonArticulationRootAPI")
            set_schema_attribute(child_body_over, "newton:jointsAddMobility", True)

    return body_prim


def is_kinematic(body: mujoco.MjsBody, physics_prim: Usd.Prim) -> bool:
    if body.mocap:
        return True

    kinematic_attr = UsdPhysics.RigidBodyAPI(physics_prim.GetParent()).GetKinematicEnabledAttr()
    return kinematic_attr and kinematic_attr.Get()


def has_articulated_descendants(body: mujoco.MjsBody) -> bool:
    # Recursively check if this body has child bodies connected
    # by non-free joints or implicit fixed joints
    for child_body in body.bodies:
        # a child body without joints indicates a fully-constrained relationship,
        # which we do consider an articulation, as the USD equivalent will have
        # a PhysicsFixedJoint between the bodies
        if not child_body.joints:
            return True
        if child_body.joints:
            for joint in child_body.joints:
                if joint.type != mujoco.mjtJoint.mjJNT_FREE:
                    return True
        # Recursively check all descendants until we find a body with non-free joints
        if has_articulated_descendants(child_body):
            return True
    return False


def extract_inertia(fullinertia: np.ndarray) -> tuple[Gf.Quatf, Gf.Vec3f]:
    mat = np.zeros((3, 3))
    mat[0, 0] = fullinertia[0]
    mat[1, 1] = fullinertia[1]
    mat[2, 2] = fullinertia[2]
    mat[0, 1] = fullinertia[3]
    mat[1, 0] = fullinertia[3]
    mat[0, 2] = fullinertia[4]
    mat[2, 0] = fullinertia[4]
    mat[1, 2] = fullinertia[5]
    mat[2, 1] = fullinertia[5]

    # mju_eig3 expects flattened column-major matrix
    flat_mat = mat.flatten("F")

    eigval = np.zeros(3)
    eigvec = np.zeros(9)
    quat = np.zeros(4)

    # Call mju_eig3 to get principal axes and diagonal inertia
    mujoco.mju_eig3(eigval, eigvec, quat, flat_mat)
    diag_inertia = Gf.Vec3f(*eigval)

    return convert_quatf(quat), diag_inertia


def get_body_name(body: mujoco.MjsBody) -> str:
    if body.name:
        return body.name
    else:
        return "Body"
