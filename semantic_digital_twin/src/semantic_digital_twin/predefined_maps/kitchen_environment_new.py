"""
The kitchen environment registered to the robot's localization map
``apartment_master1_e57``.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass, field

from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
    KitchenMeasurements,
    KitchenWindowWall,
)
from semantic_digital_twin.world import World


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
            coffee_table_center_x=4.49,
            coffee_table_center_y=2.225,
            cupboard_center_x=4.78,
            cupboard_center_y=4.71,
            window_wall=KitchenWindowWall(start_y=-2.71),
        )
    )
    """
    Kitchen geometry with the placements read off the localization map.
    """

    def _build_cupboard(self, *, world: World) -> None:
        """
        Add the cupboard without doors, unlike
        :meth:`KitchenEnvironment._build_cupboard`.
        """
        self._build_open_cupboard(world=world)
