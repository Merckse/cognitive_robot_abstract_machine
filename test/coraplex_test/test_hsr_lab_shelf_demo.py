"""
Tests for the plan of the HSR taking a cereal box from the dining table to the second
last layer of the cupboard, where the robot chooses itself where on the layer the box
goes.

The plan is built without being run, so these tests need no physics.
"""

from __future__ import annotations

import sys
from types import ModuleType

import numpy as np
import pytest
from coraplex.robot_plans.actions.core.placing import PlaceAction
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    ShelfLayer,
)
from typing_extensions import TYPE_CHECKING

from .hsr_demo_loading import load_hsr_demo
from .hsr_lab_plan_reading import LabDemonstrationPlan

if TYPE_CHECKING:
    from krrood_spatial_math.spatial_types import Pose
    from typing_extensions import Iterator

pytestmark = pytest.mark.skipif(
    not HSRB.is_description_installed(),
    reason="The description of the HSR is not installed",
)

# %% the plan, built without being run


@pytest.fixture(scope="module")
def shelf_demo() -> Iterator[ModuleType]:
    """
    The HSR demo's ``demo_lab_cereal_to_shelf`` module, registered under its name while
    the tests run.
    """
    module = load_hsr_demo("demo_lab_cereal_to_shelf.py")
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(sys.modules, module.__name__, module)
        yield module


@pytest.fixture(scope="module")
def plan_as_configured(shelf_demo: ModuleType) -> LabDemonstrationPlan:
    """
    The plan with the scene the demonstration builds by default, a milk carton taking up
    the middle of the front of the layer.
    """
    return LabDemonstrationPlan.built_by(
        shelf_demo.LabCerealShelvingDemonstration(headless=True)
    )


@pytest.fixture(scope="module")
def plan_with_empty_layer(shelf_demo: ModuleType) -> LabDemonstrationPlan:
    """
    The plan with nothing on the layer the cereal is put on.
    """
    return LabDemonstrationPlan.built_by(
        shelf_demo.LabCerealShelvingDemonstration(headless=True, milk_on_layer=None)
    )


@pytest.fixture(scope="module")
def place_poses(plan_as_configured: LabDemonstrationPlan) -> list[Pose]:
    """
    Every pose the place step may try with the milk on the layer, in order.
    """
    return list(plan_as_configured.place_poses)


# %% where the cereal goes


def test_the_cereal_goes_on_the_second_last_layer_of_the_cupboard(
    plan_as_configured: LabDemonstrationPlan,
) -> None:
    """
    Exactly one layer of the cupboard lies above the one the cereal is put on.
    """
    layer = plan_as_configured.place_poses.front.layer
    layers = plan_as_configured.cupboard.get_objects_of_type(ShelfLayer)

    layers_above = [
        other
        for other in layers
        if float(other.root.global_pose.z) > float(layer.root.global_pose.z)
    ]

    assert len(layers_above) == 1


def test_the_robot_chooses_where_on_the_layer_the_cereal_goes(
    shelf_demo: ModuleType, plan_as_configured: LabDemonstrationPlan
) -> None:
    """
    The place is an underspecified statement, whose pose is drawn from the poses free on
    the layer when the robot gets there.
    """
    assert plan_as_configured.place.statement._type_ is PlaceAction
    assert isinstance(plan_as_configured.place_poses, shelf_demo.PlacePosesOnShelfLayer)


def test_the_doors_of_the_cupboard_leave_the_layer_free(
    plan_as_configured: LabDemonstrationPlan,
) -> None:
    """
    The doors are opened wide before the plan begins, so neither stands before any part
    of the layer.
    """
    cupboard_root = plan_as_configured.cupboard.root
    layer_box = plan_as_configured.place_poses.front.layer.root.collision.as_bounding_box_collection_in_frame(
        cupboard_root
    ).bounding_box()

    for door in plan_as_configured.cupboard.doors:
        door_box = door.root.collision.as_bounding_box_collection_in_frame(
            cupboard_root
        ).bounding_box()
        assert door_box.max_y <= layer_box.min_y or door_box.min_y >= layer_box.max_y


# %% the space the cereal takes up


def test_every_place_pose_stands_the_cereal_wholly_on_the_layer(
    plan_as_configured: LabDemonstrationPlan, place_poses: list[Pose]
) -> None:
    """
    The cereal rests on the layer's top and nowhere hangs over its edges.
    """
    surface = plan_as_configured.place_poses.front.layer.supporting_surface
    surface_box = plan_as_configured.place_poses.front.surface_box

    for pose in place_poses:
        cereal_box = plan_as_configured.compute_object_box(
            plan_as_configured.cereal, pose, surface
        )
        assert cereal_box.min_z == pytest.approx(surface_box.max_z, abs=1e-6)
        assert surface_box.min_x <= cereal_box.min_x
        assert cereal_box.max_x <= surface_box.max_x
        assert surface_box.min_y <= cereal_box.min_y
        assert cereal_box.max_y <= surface_box.max_y


def test_no_place_pose_overlaps_the_milk(
    plan_as_configured: LabDemonstrationPlan, place_poses: list[Pose]
) -> None:
    """
    The cereal is only ever set down on space of the layer the milk leaves free.
    """
    surface = plan_as_configured.place_poses.front.layer.supporting_surface
    [milk] = plan_as_configured.place_poses.front.layer.objects
    milk_box = milk.root.collision.as_bounding_box_collection_in_frame(
        surface
    ).bounding_box()

    for pose in place_poses:
        cereal_box = plan_as_configured.compute_object_box(
            plan_as_configured.cereal, pose, surface
        )
        assert (
            cereal_box.max_x <= milk_box.min_x
            or cereal_box.min_x >= milk_box.max_x
            or cereal_box.max_y <= milk_box.min_y
            or cereal_box.min_y >= milk_box.max_y
        )


# %% the way the hand reaches in


def test_the_hand_points_into_the_cupboard_at_every_place_pose(
    plan_as_configured: LabDemonstrationPlan, place_poses: list[Pose]
) -> None:
    """
    The cereal is turned so that the hand holding it reaches in through the opening.
    """
    object_T_grasp = plan_as_configured.taking.grasp.grasp_pose.to_np()

    for pose in place_poses:
        approach = (pose.to_np() @ object_T_grasp)[:2, 0]
        assert float(approach @ plan_as_configured.inward_direction) == pytest.approx(
            1.0
        )


def test_the_milk_never_stands_in_the_way_in(
    plan_as_configured: LabDemonstrationPlan, place_poses: list[Pose]
) -> None:
    """
    The cereal is carried in straight from the front, so wherever it is set down, the
    milk stands either beside its way in, with room for the fingers, or behind it.
    """
    world = plan_as_configured.world
    inward = plan_as_configured.inward_direction
    sideways = np.array([-inward[1], inward[0]])
    [milk] = plan_as_configured.place_poses.front.layer.objects
    milk_box = milk.root.collision.as_bounding_box_collection_in_frame(
        world.root
    ).bounding_box()
    milk_corners = milk_box.get_points()
    clearance = plan_as_configured.place_poses.finger_clearance

    for pose in place_poses:
        cereal_corners = plan_as_configured.compute_object_box(
            plan_as_configured.cereal, pose, world.root
        ).get_points()
        cereal_sideways = [
            float(point.to_np()[:2] @ sideways) for point in cereal_corners
        ]
        milk_sideways = [float(point.to_np()[:2] @ sideways) for point in milk_corners]
        beside = max(cereal_sideways) + clearance <= min(milk_sideways) or min(
            cereal_sideways
        ) - clearance >= max(milk_sideways)
        cereal_depths = [float(point.to_np()[:2] @ inward) for point in cereal_corners]
        milk_depths = [float(point.to_np()[:2] @ inward) for point in milk_corners]
        behind = min(milk_depths) >= min(cereal_depths)
        assert beside or behind


def test_the_place_poses_nearest_the_middle_of_the_front_come_first(
    plan_as_configured: LabDemonstrationPlan, place_poses: list[Pose]
) -> None:
    """
    The poses the hand reaches least far in for, from the robot's side, are tried first.
    """
    front = plan_as_configured.place_poses.front
    surface = front.layer.supporting_surface

    distances = [
        float(
            np.linalg.norm(
                plan_as_configured.world.transform(pose, surface).to_np()[:2, 3]
                - front.middle
            )
        )
        for pose in place_poses
    ]

    assert distances == sorted(distances)


def test_on_an_empty_layer_the_cereal_goes_straight_ahead_of_the_robot(
    plan_with_empty_layer: LabDemonstrationPlan,
) -> None:
    """
    With nothing on the layer, the first pose tried is the one in front of the middle of
    the front edge, so the robot reaches straight ahead.
    """
    [pose] = plan_with_empty_layer.first_place_poses(1)
    inward = plan_with_empty_layer.inward_direction
    sideways = np.array([-inward[1], inward[0]])
    standing = plan_with_empty_layer.shelf_standing_pose.to_np()[:2, 3]
    cereal_box = plan_with_empty_layer.compute_object_box(
        plan_with_empty_layer.cereal, pose, plan_with_empty_layer.cereal.root
    )

    offset_sideways = float((pose.to_np()[:2, 3] - standing) @ sideways)

    assert abs(offset_sideways) < min(cereal_box.depth, cereal_box.width) / 2


# %% where the robot stands


def test_the_cereal_is_taken_from_a_short_side_of_the_table(
    shelf_demo: ModuleType, plan_as_configured: LabDemonstrationPlan
) -> None:
    """
    The cereal stands nearer one of the table's short edges than either long edge, and
    the robot stands beyond the short edges, facing along the table's long side.
    """
    world = plan_as_configured.world
    table = world.get_semantic_annotation_by_name(
        shelf_demo.SceneBody.DINING_TABLE
    ).root
    box = table.collision.as_bounding_box_collection_in_frame(table).bounding_box()
    long_axis, short_axis = np.eye(2)[np.argsort([box.depth, box.width])[::-1]]
    half_length, half_width = (
        max(box.depth, box.width) / 2,
        min(box.depth, box.width) / 2,
    )
    table_P_cereal = world.transform(
        plan_as_configured.cereal.root.global_pose, table
    ).to_np()[:2, 3]
    table_T_taking = world.transform(plan_as_configured.taking_pose, table).to_np()

    assert half_length - abs(float(table_P_cereal @ long_axis)) < half_width - abs(
        float(table_P_cereal @ short_axis)
    )
    assert abs(float(table_T_taking[:2, 3] @ long_axis)) > half_length
    assert abs(float(table_T_taking[:2, 0] @ long_axis)) == pytest.approx(1.0)


def test_the_cereal_is_taken_across_its_thinnest_side(
    plan_as_configured: LabDemonstrationPlan,
) -> None:
    """
    The fingers close across the thinnest horizontal side of the box.
    """
    cereal_root = plan_as_configured.cereal.root
    box = cereal_root.collision.as_bounding_box_collection_in_frame(
        cereal_root
    ).bounding_box()
    thinnest_axis = np.eye(3)[int(np.argmin([box.depth, box.width]))]
    closing_axis = plan_as_configured.taking.grasp.grasp_pose.to_np()[:3, 1]

    assert abs(float(closing_axis @ thinnest_axis)) == pytest.approx(1.0)


def test_the_robot_stands_facing_into_the_cupboard_before_the_layer(
    plan_as_configured: LabDemonstrationPlan,
) -> None:
    """
    The robot stands the configured distance before the middle of the layer's front
    edge, facing in through the opening.
    """
    world = plan_as_configured.world
    front = plan_as_configured.place_poses.front
    world_T_standing = world.transform(
        plan_as_configured.shelf_standing_pose, world.root
    ).to_np()
    surface_T_world = world.compute_forward_kinematics_np(
        front.layer.supporting_surface, world.root
    )
    standing_in_surface = (surface_T_world @ world_T_standing)[:2, 3]

    assert float(
        world_T_standing[:2, 0] @ plan_as_configured.inward_direction
    ) == pytest.approx(1.0)
    assert float(np.linalg.norm(standing_in_surface - front.middle)) == pytest.approx(
        plan_as_configured.demonstration.shelf_standing_distance
    )
