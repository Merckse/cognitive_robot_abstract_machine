"""
The kitchen environment registered to the robot's localization map
``apartment_master1_e57``.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix

from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
    KitchenMeasurements,
    KitchenWindowWall,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Color, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body


# %% Environment construction
@dataclass(kw_only=True)
class LocalizationMapKitchenEnvironment(KitchenEnvironment):
    """
    The :class:`KitchenEnvironment` with its kitchen run, island, sofa, coffee table and
    cupboard placed where the localization map ``apartment_master1_e57`` shows them, and
    with a cupboard that has no doors.
    """

    measurements: KitchenMeasurements = field(
        default_factory=lambda: KitchenMeasurements(
            wall_interior_y=-2.68,
            refrigerator_wall_interior_x=0.105,
            refrigerator_return_interior_y=-1.71,
            refrigerator_left_x=0.545,
            island_center_x=3.59,
            island_center_y=0.209,
            sofa_center_x=3.78,
            sofa_center_y=0.977,
            dining_table_surface_height=0.736,
            coffee_table_center_x=4.49,
            coffee_table_center_y=2.225,
            kitchen_floor_start_y=-2.68,
            floor_window_side_x=5.071,
            bathroom_floor_window_side_x=5.071,
            cupboard_center_x=4.773,
            cupboard_center_y=4.71,
            cupboard_shelf_center_heights=(0.088, 0.531, 1.043, 1.477),
            window_wall=KitchenWindowWall(start_y=-2.71).move_away_from_room(
                distance=0.085
            ),
        )
    )
    """
    Kitchen geometry with the placements read off the localization map.
    """

    cupboard_plinth_height: float = 0.078
    """
    Height of the solid plinth under the lowest shelf layer, in metres.
    """

    def _build_cupboard(self, *, world: World) -> None:
        """
        Add the cupboard without doors, unlike
        :meth:`KitchenEnvironment._build_cupboard`.
        """
        self._build_open_cupboard(world=world)
        self._add_cupboard_plinth(world=world)

    def _add_cupboard_plinth(self, *, world: World) -> None:
        """
        Fill the space under the lowest shelf layer up to
        :attr:`cupboard_plinth_height`.
        """
        scale = Scale(
            self._cupboard_scale.x, self._cupboard_scale.y, self.cupboard_plinth_height
        )
        shapes = ShapeCollection([Box(scale=scale, color=Color.WHITE())])
        plinth = Body(
            name=PrefixedName("cupboard_plinth"), collision=shapes, visual=shapes
        )
        cupboard = world.get_semantic_annotation_by_name("cupboard")
        with world.modify_world():
            world.add_connection(
                FixedConnection(
                    parent=cupboard.root,
                    child=plinth,
                    parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                        z=(self.cupboard_plinth_height - self._cupboard_scale.z) / 2
                    ),
                )
            )
