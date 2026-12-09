# SPDX-FileCopyrightText: Copyright (c) 2025 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
from dataclasses import dataclass
from typing import TYPE_CHECKING

import mujoco
import usdex.core
from pxr import Sdf, Usd

if TYPE_CHECKING:
    from .geom import _PhysicsMaterialIndex

__all__ = ["ConversionData", "Tokens"]


class Tokens:
    Asset = usdex.core.getAssetToken()
    Library = usdex.core.getLibraryToken()
    Contents = usdex.core.getContentsToken()
    Geometry = usdex.core.getGeometryToken()
    Materials = usdex.core.getMaterialsToken()
    Textures = usdex.core.getTexturesToken()
    Payload = usdex.core.getPayloadToken()
    Physics = usdex.core.getPhysicsToken()
    # Mujoco element types exist within namespaces, use separate dictionaries to avoid clashes
    PhysicsBodies = "PhysicsBodies"
    PhysicsJoints = "PhysicsJoints"
    PhysicsSites = "PhysicsSites"
    PhysicsTendons = "PhysicsTendons"


@dataclass
class ConversionData:
    spec: mujoco.MjSpec
    model: mujoco.MjModel | None
    content: dict[Tokens, Usd.Stage]
    libraries: dict[Tokens, Usd.Stage]
    references: dict[Tokens, dict[str, Usd.Prim]]
    geom_targets: dict[str, Sdf.Path]
    name_cache: usdex.core.NameCache
    scene: bool
    openpbr: bool
    comment: str
    physics_material_index: "_PhysicsMaterialIndex | None" = None

    def get_model(self) -> mujoco.MjModel:
        """Compile the spec on demand, caching the result. Raises if compilation fails.

        A copy is compiled because ``MjSpec.compile()`` mutates the spec it is called on,
        and conversion reads from the spec throughout.
        """
        if self.model is None:
            self.model = self.spec.copy().compile()
        return self.model
