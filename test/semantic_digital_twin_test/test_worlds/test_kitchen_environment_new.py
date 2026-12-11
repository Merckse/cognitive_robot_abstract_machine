"""
Tests for the kitchen environment registered to the localization map.
"""

from __future__ import annotations

import numpy as np
import pytest

from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.predefined_maps.kitchen_environment_new import (
    LocalizationMapKitchenEnvironment,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    ShelfLayer,
)
from semantic_digital_twin.world import World

# %% fixtures


@pytest.fixture(scope="module")
def localization_map_kitchen() -> LocalizationMapKitchenEnvironment:
    """
    The environment whose world the tests build.
    """
    return LocalizationMapKitchenEnvironment()


@pytest.fixture(scope="module")
def localization_map_kitchen_world(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
) -> World:
    """
    The world of the kitchen registered to the localization map.
    """
    return localization_map_kitchen.create_world()


def collision_world_bounds(world: World, body_name: str) -> np.ndarray:
    """
    Return a body's collision mesh bounds in the world root frame.
    """
    body = world.get_body_by_name(body_name)
    mesh = body.collision.combined_mesh.copy()
    mesh.apply_transform(world.compute_forward_kinematics_np(world.root, body))
    return mesh.bounds


# %% doorless cupboard


def test_cupboard_has_no_doors(localization_map_kitchen_world: World) -> None:
    """
    The cupboard of the mapped kitchen is open: it carries no door.
    """
    cupboard = localization_map_kitchen_world.get_semantic_annotation_by_name(
        "cupboard"
    )

    assert cupboard.doors == []


def test_cupboard_keeps_its_shelf_layers(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    Removing the doors keeps all measured shelf layers inside the cupboard.
    """
    cupboard = localization_map_kitchen_world.get_semantic_annotation_by_name(
        "cupboard"
    )

    assert {shelf.name.name for shelf in cupboard.get_objects_of_type(ShelfLayer)} == {
        f"cupboard_shelf_{index}"
        for index in range(
            len(localization_map_kitchen.measurements.cupboard_shelf_center_heights)
        )
    }


def test_original_kitchen_cupboard_keeps_its_doors() -> None:
    """
    The original kitchen still hinges its two doors to the cupboard.
    """
    world = KitchenEnvironment().create_world()
    cupboard = world.get_semantic_annotation_by_name("cupboard")

    assert {door.name.name for door in cupboard.doors} == {
        "cupboard_door_left",
        "cupboard_door_right",
    }


def test_cupboard_plinth_is_solid_up_to_its_height(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    No gap is left under the lowest shelf layer.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, "cupboard_plinth")

    assert np.allclose(
        bounds[:, 2], [0.0, localization_map_kitchen.cupboard_plinth_height]
    )


# %% placements


def test_cupboard_stands_at_its_measured_centre(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The cupboard carcass is centred on its measured position.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, "cupboard")

    assert np.allclose(
        bounds[:, :2].mean(axis=0),
        [
            localization_map_kitchen.measurements.cupboard_center_x,
            localization_map_kitchen.measurements.cupboard_center_y,
        ],
    )


def test_kitchen_run_backs_onto_its_wall(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The refrigerator and the worktop of the kitchen run stand against the wall behind
    them.
    """
    wall_interior_y = localization_map_kitchen.measurements.wall_interior_y

    for body_name in ("refrigerator", "counter_top"):
        bounds = collision_world_bounds(localization_map_kitchen_world, body_name)
        assert np.isclose(bounds[0, 1], wall_interior_y)


def test_window_sill_starts_at_its_measured_edge(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The sill edge facing the room lies at its measured position.
    """
    bounds = collision_world_bounds(
        localization_map_kitchen_world, "north_window_2_sill"
    )

    assert np.isclose(
        bounds[0, 0],
        localization_map_kitchen.measurements.window_wall.sill_front_x,
    )


@pytest.mark.parametrize(
    "floor_name", ["kitchen_floor", "living_room_floor", "bathroom_floor"]
)
def test_floor_reaches_the_window_wall(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
    floor_name: str,
) -> None:
    """
    No strip is left between a floor and the window wall.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, floor_name)

    assert np.isclose(
        bounds[1, 0], localization_map_kitchen.measurements.window_wall.interior_x
    )


def test_refrigerator_starts_at_its_measured_side(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The refrigerator side facing the refrigerator wall lies at its measured position.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, "refrigerator")

    assert np.isclose(
        bounds[0, 0], localization_map_kitchen.measurements.refrigerator_left_x
    )


def test_coffee_table_stands_at_its_measured_centre(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The coffee table top is centred on its measured position.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, "coffee_table")

    assert np.allclose(
        bounds[:, :2].mean(axis=0),
        [
            localization_map_kitchen.measurements.coffee_table_center_x,
            localization_map_kitchen.measurements.coffee_table_center_y,
        ],
    )


# %% dining table


def test_dining_table_surface_lies_at_its_measured_height(
    localization_map_kitchen: LocalizationMapKitchenEnvironment,
    localization_map_kitchen_world: World,
) -> None:
    """
    The top face of the dining table plate lies at its measured height.
    """
    bounds = collision_world_bounds(localization_map_kitchen_world, "dining_table")

    assert np.isclose(
        bounds[1, 2],
        localization_map_kitchen.measurements.dining_table_surface_height,
    )


@pytest.mark.parametrize("leg_index", range(4))
def test_dining_table_leg_reaches_from_floor_to_plate(
    localization_map_kitchen_world: World, leg_index: int
) -> None:
    """
    A leg stands on the floor and ends at the underside of the plate.
    """
    plate = collision_world_bounds(localization_map_kitchen_world, "dining_table")
    leg = collision_world_bounds(
        localization_map_kitchen_world, f"dining_table_leg_{leg_index}"
    )

    assert np.allclose(leg[:, 2], [0.0, plate[0, 2]], atol=1e-6)
