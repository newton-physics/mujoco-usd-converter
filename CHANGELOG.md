# Unreleased

## Features

- Added conversion of inline and builtin MJCF meshes
  - The converted geometry includes MuJoCo's generated convex-hull faces when no faces are provided
- Added conversion of cameras to `UsdGeom.Camera` prims with `MjcCameraAPI`, which MuJoCo 4.2 added to the MjcPhysics schema
  - Cameras were previously skipped with a warning
  - USD cameras have a single focal length, so a camera with different horizontal and vertical focal lengths keeps the vertical one, with a warning
  - A camera that targets the world body is converted without its target, with a warning, because MuJoCo's USD decoder cannot load a camera that targets the default prim

## Fixes

- Reused physics materials whose contact parameters match at the precision authored in USD
  - Models with many distinct physics materials also convert faster
- Fixed implicit body-based weld poses for rotated bodies, so the initial joint frames agree with MuJoCo
- Fixed `equality/connect` and `equality/weld` joints disabling collisions between their bodies in USD
  - `physics:collisionEnabled` is now authored `true` on those joints
  - Explicit contact exclusions and other collision filters still apply
- Added a warning for MuJoCo 4.2's tendon capstan friction, which is not supported
  - The MjcPhysics schema has no capstan friction attributes, so a tendon's frictional sites and wrapping geoms are converted as frictionless bends

## Dependencies

- Updated to `mujoco-core>=4.2.0,<4.3` to align with Newton 1.10
- Updated to `usd-exchange>=3.1.0,<4`, which still uses OpenUSD 26.08
- Updated to `tinyobjloader>=2.0.1,<3`, its first stable 2.0 release
  - Installing on Python 3.13 no longer builds `tinyobjloader` from source, which required a C++ compiler
  - OBJ meshes load faster and with less memory; the converted USD is unchanged

# 0.11.0

## Fixes

- Fixed out-of-range material values stopping the conversion or being written unclamped
  - `shininess`, `metallic`, and the alpha of `rgba` outside `[0, 1]` are clamped to the range with a warning, instead of stopping the conversion with a `usd-exchange` error
  - `rgba` color channels outside `[0, 1]` are clamped with a warning, instead of being written as out-of-range colors
  - The warning names the material and attribute as written in the MJCF; the `shininess` warning explains that MuJoCo's `shininess` is a normalized value of the OpenGL shininess, so `roughness` is `1 - shininess`
  - Negative `emission` values are ignored with a warning, where they were previously ignored silently
- Stopped authoring `mjc:solmix`, which MuJoCo 4.1 removed from geoms and the MjcPhysics schema
  - MuJoCo 4.1 no longer accepts `solmix` on MJCF geoms; use `priority` when one collider's contact parameters should take precedence
- Added a warning for MuJoCo 4.1's tendon spools, which are not supported
  - The MjcPhysics schema cannot mark a tendon's geom wrap as a spool, so a geom with `turns` is converted as an ordinary wrap and the tendon no longer winds around it
- Added a warning for MuJoCo 4.1's `solmix` and `fricmix` options, which are not supported
  - The MjcPhysics schema has no contact parameter mixing options, so MuJoCo's USD decoder uses the default `average` and `max` mixing

## Dependencies

- Updated to `mujoco-core>=4.1.0,<4.2` to align with Newton 1.9

# 0.10.0

## Breaking Changes

- Removed support for Python 3.10, which MuJoCo 4.0 and Newton releases after 1.7 no longer support

## Features

- Added `mjc:flag:sleep` and `mjc:option:sleep_tolerance` authoring, which MuJoCo 4.0 added to the MjcPhysics schema

## Fixes

- Fixed bodies with a collider that MuJoCo gives no mass being heavier than in MuJoCo
  - UsdPhysics accumulates mass from every collider, so a collider outside `inertiagrouprange` added mass that MuJoCo ignores
  - UsdPhysics reads a zero `physics:mass` or `physics:density` as unspecified, so a collider with `mass="0"` or `density="0"`, such as a zero density collision proxy, was given mass from its volume at the default density
  - Bodies with such a collider now have MuJoCo's compiled mass properties authored, as for bodies whose mass comes from a visual geom
  - Colliders with `density="0"` now author `physics:density = 0`, as `mass="0"` already authored `physics:mass = 0`, which MuJoCo's USD decoder reads as massless
  - USD cannot express a massless body, so a body that MuJoCo compiles as massless, such as one made only of zero density colliders, still has its mass inferred from its colliders by UsdPhysics readers
- Fixed MuJoCo's USD decoder ignoring an `inertiagrouprange` that keeps one end at its default, such as `"0 1"`
  - The decoder applies `mjc:compiler:inertiaGroupRange:min` and `mjc:compiler:inertiaGroupRange:max` only when both are authored, so both are now authored whenever the range differs from the default
- Added a warning for MuJoCo 4.0's joint and tendon `springyield` attribute, which is not supported
  - The MjcPhysics schema has no plasticity attributes, so these joints and tendons are converted as purely elastic

## Dependencies

- Updated to `mujoco-core>=4.0.1,<4.1` to align with Newton 1.9
  - MuJoCo 4.0 moved its Python bindings into `mujoco-core`, which only depends on `numpy`
  - The converter no longer installs MuJoCo Studio or the `glfw`, `pyopengl`, `absl-py`, `etils`, and `websockets` dependencies of the `mujoco` package; install `mujoco` alongside the converter to use its viewer or renderers
  - When upgrading an environment that has `mujoco` 3.x installed, run `pip uninstall -y mujoco` first, because `mujoco` and `mujoco-core` install into the same `mujoco` package and the leftover 3.x files make `import mujoco` fail
  - If the converter was already upgraded, repair the environment with `pip uninstall -y mujoco && pip install --force-reinstall --no-deps mujoco-core`

# 0.9.1

## Fixes

- Added a warning when a joint is `joint1` of multiple joint equalities
  - A joint equality is authored onto its `joint1` follower joint, which can only mimic one joint, so only the last of these equalities is preserved
  - Models that couple several joints to one driven joint by listing it as `joint1` of each equality lose all but one coupling in USD
  - List the driven joint as `joint2` of each equality, which makes it the leader, to preserve every coupling
- Fixed small rotations of bodies, geoms, sites, cameras, lights, frames, and mesh `refquat` being lost or rounded
  - Rotations below about 0.03 degrees were authored as identity, and slightly larger ones were quantized, such as the 0.05 degree `quat` of the Booster T1 `AL1` and `AR1` bodies, which was authored about 11% too large
  - Some authored `xformOp:orient` and `physics:localRot0` quaternions flip sign (`q` becomes `-q`), which represents the same rotation

# 0.9.0

## Breaking Changes

- Renamed `inputs:DiffuseTexture` to `inputs:ColorTexture` on textured materials, following `usd-exchange` 3
- Visual materials now include an OpenPBR (MaterialX) shader, so their Material Interface inputs have changed
  - `diffuseColor` is now `color`, and emissive materials have an `emissiveLuminance` input
  - Use `--no-openpbr` to author the previous `UsdPreviewSurface` only materials

## Features

- Added OpenPBR (MaterialX) shaders to visual materials, alongside the existing `UsdPreviewSurface` shaders
  - Both shaders are driven by a shared Material Interface, so renderers with MaterialX support render the OpenPBR shader and all others fall back to `UsdPreviewSurface`
  - Materials without `shininess` keep the `UsdPreviewSurface` default roughness of 0.5 in both shaders
  - Emissive colors use an OpenPBR `emission_luminance` of 1000 nits, the `usd-exchange` default
  - OpenPBR limits emissive colors to 1.0, so brighter colors are normalized and the excess is carried by the luminance
  - Added the `--no-openpbr` CLI flag and `openpbr` converter argument to author only `UsdPreviewSurface` shaders
- Added support for Python 3.13

## Fixes

- Fixed meshes with `refpos` or `refquat` being displaced and rotated relative to MuJoCo
  - As in MuJoCo, `refpos` and `refquat` now define the frame that the mesh file's vertices are expressed in
  - The mesh points are authored as they appear in the mesh file, and the mesh transform moves them into the mesh frame
  - If a non-uniform `scale` would shear the rotated mesh, which a USD transform cannot represent, the `refpos` and `refquat` are baked into the mesh points and normals, and only the `scale` is authored on the transform
- Fixed mesh geoms with a `pos`, `quat`, or enclosing `frame` misplacing meshes that have a `refpos` or `refquat`
  - The reference pose was applied in the parent body's frame rather than the geom's frame
- Fixed hinge `mjc:ref` and `mjc:springref` of `angle="radian"` models being read as degrees when converting without a physics scene
  - These attributes use the units of `mjc:compiler:angle`, which is only authored on the PhysicsScene, so without one its default of `degree` applies
  - Without a PhysicsScene, hinge `ref` and `springref` are now authored in degrees
  - Newton 1.7 and MuJoCo's USD decoder read them this way, while earlier Newton releases read them as radians regardless of `mjc:compiler:angle`
- Fixed hinge angles of attached models with a different `<compiler angle>` than the top level model
  - An attached model keeps its own compiler, so its joint `ref`, `springref`, and `range` were authored in the wrong units
  - `ref` and `springref` are now converted to the units of `mjc:compiler:angle`, and joint limits are converted to degrees based on the joint's own compiler
- Fixed `euler`, `axisangle`, `xyaxes`, and `zaxis` orientations of attached models with a different `<compiler angle>` or `eulerseq` than the top level model
  - They are now resolved with the attached model's own compiler, as MuJoCo does
- Fixed limits of attached models with `autolimits="true"` inside a model with `autolimits="false"`
  - Joint limits with a `range` but no `limited` were dropped, since `autolimits` was read from the top level model
  - The PhysicsScene's `mjc:compiler:autoLimits = false` makes MuJoCo reject `auto` limits that have a range, so for attached models that allow them the joint, tendon, and actuator `limited` attributes are now authored as `true` or `false`
- Fixed joints with `limited="auto"` and a reversed `range` being authored with reversed limits
  - As in MuJoCo, an `auto` limit is only active when the lower bound of its `range` is less than the upper bound
- Fixed the mass of attached bodies whose model has different inertia compiler settings than the top level model
  - Whether a non-colliding geom contributes mass was decided with the top level `inertiafromgeom` and `inertiagrouprange` rather than the attached model's own
  - The PhysicsScene describes only the top level model's `inertiaFromGeom`, `inertiaGroupRange`, `boundMass`, `boundInertia`, and `balanceInertia`, so attached bodies compiled with other values, including bodies with an explicit `<inertial>`, now have MuJoCo's compiled mass properties authored
  - MuJoCo's USD decoder still infers every body's mass from its geoms when the PhysicsScene's `mjc:compiler:inertiaFromGeom` is `true`
- Fixed emissive colors being brighter than in MuJoCo
  - MuJoCo displays `emission` times the authored sRGB `rgba`, so that product is now converted to linear, rather than scaling the linear `rgba` by `emission`
  - Previously an `emission` below 1 was converted too bright, and colors reached white at a different `emission` than in MuJoCo

## Dependencies

- Updated `mujoco` to `>=3.16.0,<3.18` to align with Newton 1.8
- Updated to `usd-exchange>=3.0.1`, which uses OpenUSD 26.08
  - `usd-exchange` 2.x and OpenUSD 25.05 are no longer supported

# 0.8.0

## Fixes

- Fixed conversion failing for models with `pid`, `dcmotor`, or `orientation` actuators
  - The MjcPhysics schema has no tokens for MuJoCo's `pid`, `dcmotor`, and `so3` gain types, `dcmotor` and `so3` bias types, or `pid` and `dcmotor` dyn types
  - MuJoCo's USD decoder and Newton don't support these types either, and would silently treat them as `fixed` gain, `none` bias, and `none` dyn
  - Actuators using them are now skipped with a warning, and the rest of the model converts
- Stopped authoring the deprecated `mjc:damping` alias
  - MuJoCo 3.16's USD decoder converts hinge `newton:damping` from per-degree to per-radian units
  - Slide damping needs no unit conversion, and MuJoCo's USD decoder does not import ball joints
- Fixed mesh colliders with MuJoCo's default `legacy` inertia reading back as `convex` in MuJoCo 3.16
  - MuJoCo 3.16's USD decoder infers convex inertia from the `convexHull` approximation unless `mjc:inertia` is authored
  - `mjc:inertia` is now authored for `legacy` and `exact` mesh inertia, which have no Newton or UsdPhysics equivalent, even though `legacy` is the schema default
  - Stopped authoring the deprecated `mjc:inertia` alias for `convex` and `shell` mesh inertia, which the `convexHull` approximation and `newton:massModel = "shell"` preserve
- Added a warning for MuJoCo 3.16's frame `scale` and `massscale` attributes, which are not supported
  - The converter reads authored values from the MjSpec, so the contents of a scaled frame are generally converted unscaled
- Stopped disabling the follower joint of an inactive joint equality
  - A joint equality is authored onto its follower joint, where `physics:jointEnabled` disables the joint itself rather than the coupling
  - `newton:mimicEnabled` carries the equality's active state, which Newton and MuJoCo 3.16's USD decoder both read

## Dependencies

- Updated `mujoco` to `>=3.16.0,<3.17` to align with Newton 1.8

# 0.7.0

## Fixes

- Fixed conversion failure for models using MuJoCo's `discrete` integrator
  - `mjc:option:integrator = "discrete"` is authored to preserve the source intent, though it is not yet an allowed token in the MjcPhysics schema
  - MuJoCo's USD decoder ignores this token, so a warning is emitted

## Dependencies

- Updated `mujoco` to `>=3.15.0,<3.16` to align with Newton 1.7
  - MuJoCo 3.14 corrected the tendon `actuatorfrclimited` default to `auto`, so tendons that omit it no longer author `mjc:actuatorfrclimited = "false"`

# 0.6.1

## Fixes

- Stopped authoring deprecated `mjc:armature`, `mjc:frictionloss`, and `mjc:shellinertia` aliases
  - Their existing Newton equivalents preserve joint armature, joint friction, and primitive shell inertia in MuJoCo 3.12
- Retained `mjc:damping` until MuJoCo's USD decoder correctly converts angular `newton:damping` from per-degree to per-radian units
  - `newton:damping` continues to use the units required by `NewtonJointAPI`

# 0.6.0

## Dependencies

- Updated to `newton-usd-schemas>=0.5.0`
- Locked `mujoco` to `>=3.12.0,<3.13` to align with Newton 1.6 and avoid breaking changes in 3.13.x

# 0.5.0

## Dependencies

- Locked `mujoco` to `>=3.11.0,<3.12` to avoid breaking changes in 3.12.x

# 0.4.2

## Fixes

- Fixed inaccurate joint limit gains derived from solreflimit

# 0.4.1

## Fixes

- Fixed inaccurate density authoring when only mass was specified
- Fixed inaccurate mass authoring for visuals
  - Visual geoms within `inertiagrouprange` contribute to body mass in MuJoCo, and were previously authored as disabled colliders so USD would accumulate that mass
    - Per AOUSD Physics WG, a disabled collider should not contribute mass to its body. It is a bug in OpenUSD implementation that should not be exploited
  - Such geoms are now authored as purely visual, with MuJoCo's compiled mass, center of mass, and inertia authored on the owning body via `UsdPhysics.MassAPI`
  - Bodies whose mass comes solely from true colliders are left as-is, matching the authored intent of the MJCF
    - Per UsdPhysics docs, when no explicit body mass is specified, engines must accumulate implicit mass of the body using collider mass & volume
- Fixed `newton:damping` authoring to be in degrees for angular joints
- Fixed `newton:mimicCoef0` authoring to be in degrees for angular joints
  - MJCF authors joint equality constraints in the joint's position units (radians for hinge)
  - `NewtonMimicAPI` documents `coef0` in degrees, so this needs to be converted
    - Slide followers were already correct as were `coef1`, which is dimensionless.
  - Important: Newton 1.4 and older fail to handle the degrees-to-radians conversion for `coef0` when loading USD assets
    - This is fixed in Newton 1.5 and newer
- Fixed material friction to author both static & dynamic friction from `geom/friction[0]`
  - While MuJoCo only has one value for the sliding friction bounding tangential force in the friction cone, it
    should apply whether a contact is stuck or slipping; in USD the equates to both `physics:staticFriction` and `physics:dynamicFriction`
- Fixed accidental `MjSpec` mutation caused by model compilation
  - We now copy the MjSpec before compilation to ensure the original spec remains immutable
- Fixed the reported geom `id` in mesh fitting warning diagnostic messages

# 0.4.0

## Features

- Author `NewtonJointAPI`
  - Direct value authoring for `newton:armature`, `newton:friction`, and `newton:damping`
    - The equivalent `mjc:armature`, `mjc:frictionloss`, and `mjc:damping` are still authored as well, for applications not yet parsing `NewtonJointAPI`
  - Converted value authoring for `newton:limitStiffness/damping` from `mjc:solreflimit` for limited joints, including angular per-degree scaling.
- Author `newton:jointsAddMobility = true` on all articulation roots, reflecting the intent of MuJoCo's joint description.

## Breaking Changes

- Stopped authoring MJC schema aliases which have been deprecated in MuJoCo 3.10
  - Affects some scene options, collision margin/gap, mesh max hull vertices, material rolling/torsional friction, and equality mimic metadata
  - All affected attributes have Newton equivalents which are now parsed in both MuJoCo and Newton.
- Mapped MuJoCo `margin` directly to `newton:contactMargin` and `gap` to `newton:contactGap`, matching the MuJoCo 3.10 margin/gap semantics

## Fixes

- Aligned converter output with MuJoCo 3.10 USD decoder expectations
- Bodies with fixed child bodies are now considered articulation roots

## Dependencies

- Updated to `newton-usd-schemas>=0.4.0`
- Locked `mujoco` to `>=3.10.0,<3.11` to avoid breaking changes in 3.11.x

# 0.3.0

## Features

- Apply `NewtonSiteAPI` on site prims alongside `MjcSiteAPI`
- Apply `NewtonMassAPI` with `newton:massModel = "shell"` on collision geoms with shell inertia
- Author `newton:inertia` compact tensor on bodies with full inertia matrices
- Author `newton:contactStiffness` and `newton:contactDamping` on physics materials (computed from MuJoCo solref)

## Fixes

- Fixed `mjc:flag:multiccd` authoring; it was changed to a disable bit flag in mujoco 3.8+

## Dependencies

- Updated to `newton-usd-schemas>=0.3.1`
- Locked `mujoco` to `>=3.8.1,<3.9` to avoid breaking changes in 3.9.x

# 0.2.0

## Fixes

- Fixed mesh/texture conversion for mujoco's `attach` assets
- Fixed runtime compliance with mujoco 3.8.0
  - Force-author `mjc:flag:multiccd` since the mjc schema property does not match the runtime data model in 3.8.0
  - Stiffness & damping in joints and tendons is now authored from the linear term of mujoco's new polynomial force profiles, as the mjc schema only exposes the linear coefficients.

## Dependencies

- Updated to `mujoco>=3.8.0`

# 0.1.0

## Fixes

- Visual geoms with default density & within the `inertiagrouprange` now contribute to the mass of a body
  - They are now colliders, with collision disabled, with the `MassAPI` applied and `physics:density` authored
  - This change only happens if `inertiafromgeom` is "auto" or "true"
- Normalized the `physics:principleAxes` to pass UsdPhysics validation tests
- Skipped authoring `physics:principalAxes` and `physics:diagonalInertia` when the mujoco inertia is (0, 0, 0)
  - This is invalid in UsdPhysics, but in MuJoCo it occurs on static base bodies welded to the world.
- Adjusted margin authoring to match newton runtime
  - `newton:contactMargin = geom.margin - geom.gap`
  - This change may be reverted in the future, when newton & mujoco margin/gap semantics are re-aligned

## Documentation

- Added a "Verified in Newton" column to the benchmark report
  - Note no robots have been manually verified yet, we will update this column over time

## Dependencies

- Updated to `usd-exchange==2.2.2`
- Updated to `newton-usd-schemas>=0.1.0`

# 0.1.0a7

## Features

- Added support for Connect, Joint, and Weld Equalities
- Added support for contact excludes via `UsdPhysics.FilteredPairsAPI`

## Dependencies

- Updated to `newton-usd-schemas>=0.1.0rc3`

# 0.1.0a6

## Features

- Added `NewtonPhysics` schema authoring alongside `UsdPhysics` & `MjcPhysics` equivalents
- Added fixed & spatial tendon conversion
- Improved OBJ & STL conversion performance

## Fixes

- Fixed unnamed bodies using a generic name "Body"
- Fixed geom density is now authored even when it matches the default MJCF value
- Fixed color/opacity/emission to respect mujoco defaults overrides
- Fixed sRGB to linear colorspace conversion for diffuse color
- Fixed specular color is not ignored as it does not map to `UsdPreviewSurface` appropriately
- Fixed OBJs with n-gons are now supported

## Dependencies

- Added `newton-usd-schemas>=0.1.0rc2`
- Updated to `mujoco>=3.5.0`

# 0.1.0a5

## Features

- Added material interfaces and made materials instanceable

## Fixes

- Fixed material emission

## Documentation

- Fixed license linter

## Dependencies

- Updated to `usd-exchange==2.2.0`

# 0.1.0a4

## Fixes

- Fixed `AssetPath` returned by `Converter.convert()` when layer structure is disabled

## CI/CD

- Added public CI/CD coverage for Linux ARM

## Dependencies

- Updated to `usd-exchange==2.2.0rc2`
- Updated to `mujoco==3.4.0` due to ABI breaking changes in the 3.3 series

# 0.1.0a3

## Features

- Added geom fitting around a mesh using mujoco's native fitting algorithm
- Simplified Gprim authoring using usd-exchange

## Fixes

- Removed `ArticulationRootAPI` from non-jointed bodies
- Work around an issue with mujoco's `apirate` & `island` compiler options (by locking to older mujoco)

## Documentation

- Updated copyright notice as "The Newton Developers" to align with other Newton projects. License remains Apache 2.0
- Fixed citation syntax
- Simplified GitHub Issue forms
- Updated Menageries benchmarks with latest results
- Clarified that nested bodies are now officially supported in USD 25.11
  - They also work in Newton using USD 25.05 and MuJoCO using any USD runtime

## CI/CD

- Added public CI/CD coverage for Windows & Linux x86

## Dependencies

- Updated to `usd-exchange==2.1.0`
- Locked to `mujoco==3.3.5` due to an ABI breaking change in recent releases.
  - This will be unlocked once we adopt 3.4.0 to move past the break
- Fixed deployment dev dependencies

# 0.1.0a2

## Documentation

- Improved PyPI README & standard pyproject urls
- Updated docs for Newton governance standards
  - Switched from implicit DCO to explicit CLA for code contributions
  - Switched Code of Conduct from an adapted Contributor Covenant to the exact Linux Foundation Code of Conduct
  - Switched security policy from an NVIDIA specific policy to the Newton governance policy

# 0.1.0a1

## Features

- **USD Asset Structure**
  - Output Assets are completely standalone with no dependencies on the source MJCF, OBJ, or STL files
  - Atomic Component structure with Asset Interface layer and payloaded contents
  - Separate geometry, material, and physics content layers for easy asset-reuse across domains
  - Library-based asset references for meshes and materials to avoid heavy data duplication
  - Explicit USD stage metadata with units (meters, kilograms) and up-axis (Z)
- **Body Conversion**
  - MuJoCo bodies are converted as `UsdGeom.Xform` prims with `UsdPhysics.RigidBodyAPI` applied
  - worldbody becomes the `defaultPrim` on the `Usd.Stage`
  - All bodies under the worldbody have `UsdPhysics.ArticulationRootAPI` applied to indicate the root of each kinematic tree
  - Bodies are nested in USD, exactly as in the source MJCF
  - Complete mass properties including explicit inertia & center of mass via `UsdPhysics.MassAPI`
  - Mocap bodies are supported via `UsdPhysics.RigidBodyAPI.kinematicEnabled`
- **Joint Conversion**
  - Hinge joints as `UsdPhysics.RevoluteJoint` with angular limits
  - Slide joints as `UsdPhysics.PrismaticJoint` with linear limits
  - Ball joints as `UsdPhysics.SphericalJoint` with cone angle limits
  - Free joints (bodies are free by default in USD)
  - `UsdPhysics.FixedJoints` for fully constrained parent/child bodies
  - All joints have automatic joint frame alignment between Body0 and Body1, accounting for MuJoCo joint axis, position, and orientation.
  - `MjcJointAPI` is applied to all joints specifying additional properties (e.g. armature, damping, friction loss, spring-damper)
- **Geom Conversion**
  - All visual and collision geometry is converted to USD
    - Visuals are set with `default` UsdPurpose and colliders with `guide` UsdPurpose
  - `UsdPhysics.CollisionAPI` and `MjcCollisionAPI` are applied to colliders
      - Friction is provided via a bound `UsdShade.Material` with `UsdPhysics.MaterialAPI` specifying sliding (dynamic) friction
        and `MjcMaterialAPI` specifying torsional and rolling friction
      - All other MuJoCo collision properties are authored using `MjcCollisionAPI`
  - Meshes as `UsdGeom.Mesh`
    - Automatic mesh library generation with reference-based asset structure, to avoid duplicate topology
    - STL files converted to USD using `numpy-stl` and `usd-exchange` with normal processing
    - OBJ files converted using `tinyobjloader` and `usd-exchange` with UV coordinates and normal mapping
    - `UsdPhysics.MeshCollisionAPI` and `MjcMeshCollisionAPI` applied to mesh colliders with convex hull and inertia attributes
  - Planes as `UsdGeom.Plane` with infinite plane support
  - Spheres as `UsdGeom.Sphere`
  - Boxes as `UsdGeom.Cube` with scale transforms
  - Cylinders as `UsdGeom.Cylinder`
  - Capsules as `UsdGeom.Capsule`
- **Site Conversion**
  - MuJoCo sites are converted as additional geometry prims, with `guide` UsdPurpose and `MjcSiteAPI` applied
- **Visual Material and Texture Conversion**
  - `UsdPreviewSurface` materials with color, opacity, roughness, metallic, specular, and emissive properties
  - PNG texture support with automatic texture copying and path resolution
  - Color and opacity overrides on geometry are handled via `primvars:displayColor` and `primvars:displayOpacity`
- **Actuator Conversion**
  - MuJoCo Actuators are converted as `MjcActuator` prims with `UsdRelationships` to the affected bodies, joints, and sites
- **Simulation Options**
  - Gravity direction and magnitude conversion via `UsdPhysics.Scene`
  - All other MuJoCo options & flags via `MjcSceneAPI` applied on the `UsdPhysics.Scene`
- **Prim Naming**
  - If MuJoCo names are not valid USD specifiers the are automatically transcoded & made unique & valid
  - Display name metadata preserves the original MuJoCo element names on the USD Prims
- **Command Line Interface**
  - Input is an MJCF file and default output is a USD Layer as a structured Atomic Component with an Asset Interface USDA layer
    - All heavy data is compressed binary data (via USDC layers) while lightweight data is plain text for legibility
  - Optional comment string embedded into all authored USD Layers
  - Optional Stage flattening for single-file output
  - Optionally skip the `UsdPhysics.Scene` (this may be desirable for multi-asset setups)
  - Error handling with graceful failures
  - Enable verbose output for debugging (exposes any traceback info)
- **Python API**
  - Full programmatic access via `mujoco_usd_converter.Converter` class with configurable parameters for all CLI flags
  - Enables interactive editing of the MJCF data before conversion or of the USD Layers after conversion

# Known Limitations

## USD Data Conversion

- **USD Asset Structure**
  - The value inheritance provided by MuJoCo's `defaults`, `class`, and `childclass` mechanism is baked down
    - The values are preserved faithfully on the inheriting Prims
    - A more accurate data mapping would use `UsdInherits` composition arcs to preserve modularity
  - MJCF attach, composite, and flexcomp mechanisms are baked down rather than preserved via composition arcs
    - This matches behavior of the MuJoCo parser
- **Body Conversion**
  - Body gravcomp is authored as a custom attribute rather than an official MjcPhysics schema
- **Joint Conversion**
  - Custom user properties on MuJoCo joints are not converted
- **Geom Conversion**
  - Inline XML mesh topology is not implemented for meshes without files
  - Ellipsoid conversion is not implemented
  - Height Field conversion is not implemented
  - Signed Distance Field conversion is not implemented
  - Collision filtering via the `contype` & `conaffinity` algorithm is not implemented
  - Collision property overrides via contact/pair is not implemented
- **Visual Material and Texture Conversion**
  - Secondary texture layers are not supported beyond the main diffuse texture
  - Primvars driving surface color and opacity are not supported
    - Primvars on geometry are supported only when there is no bound visual `UsdShade.Material`
  - More accurate PBR materials (e.g. OpenPBR via UsdMtlx) are not implemented
  - Only standard 2D file textures via texcoord mapping are supported. Texture Patterns or projections are not implemented.
    - This limits some of the more advanced features of the MuJoCo material/texture system, most notably checkerboards on ground planes
- **Frames (extra Transforms)**
  - Single `Frame` elements are supported, but recursive frame support is not implemented
  - All frames are baked down onto the respective body, geom, site transforms rather than introduce intermediate prims
    - This matches behavior of the MuJoCo parser
- **Other Elements**
  - Keyframe authoring via `MjcKeyframe` is not implemented
  - Camera conversion to `UsdGeom.Camera` is not implemented
  - Light conversion to `UsdLux` Prims is not implemented
  - Sensor state conversion is not implemented
  - Deformable flex & skin conversion is not implemented
  - The Visual, Statistic, and Size properties which control MuJoCo Simulate's default visualization and interactivity options are not preserved
  - Custom MuJoCo plugins & extensions are not mapped to USD

## Using the USD Asset in MuJoCo Simulate

- MuJoCo's native USD Importer may alter Prim names, mesh topology, and other properties.
  - The simulation results when loading USD in MuJoCo should match the source MJCF, but a perfect round-trip of MJCF XML is not expected.

## Using the USD Asset in other USD Ecosystem applications

- As with MJCF and `MjSpec`, the USD Asset contains nested rigid bodies within articulations.
  - Support for nested bodies in UsdPhysics is fairly new (as of USD 25.11), and some existing applications may not support this style of nesting.
- Certain typed prims (e.g. `MjcActuator`) and applied APIs (e.g. `MjcJointAPI`) are MuJoCo specific
  - These likely will not import into other applications, unless special care is taken to account for the `MjcPhysics` schemas
- Multiple joints targeting the same two bodies are converted to USD, but this can cause an over-constrained system for maximal coordinate simulators.
  - For example, 2 hinge joints operating in different axes may be interpreted as a 0 DOF system (rather than the 2 DOF system that was intended).
