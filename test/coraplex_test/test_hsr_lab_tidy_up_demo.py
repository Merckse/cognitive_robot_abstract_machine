"""
Tests for the plan of the HSR tidying up in the lab: after the cereal is put on the
shelf, the chips go from the dining table into the trash can and the milk from the shelf
to the table.

The plan is built without being run, so these tests need no physics.
"""

from __future__ import annotations

import itertools
import sys
from enum import StrEnum
from types import ModuleType

import numpy as np
import pytest
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from semantic_digital_twin.robots.hsrb import HSRB
from typing_extensions import TYPE_CHECKING

from .hsr_demo_loading import load_hsr_demo
from .hsr_lab_plan_reading import Handling, LabDemonstrationPlan

if TYPE_CHECKING:
    from typing_extensions import Callable, Iterator

pytestmark = pytest.mark.skipif(
    not HSRB.is_description_installed(),
    reason="The description of the HSR is not installed",
)

# %% the plan, built without being run


class KitchenBody(StrEnum):
    """
    The bodies of the kitchen the tests check the plan against.
    """

    MIDDLE_WALL = "middle_wall"
    """
    The wall between the dining table and the trash can, which ends in the room.
    """


@pytest.fixture(scope="module")
def tidy_up_demo() -> Iterator[ModuleType]:
    """
    The HSR demo's ``demo_lab_tidy_up`` module, registered under its name while the tests
    run.
    """
    module = load_hsr_demo("demo_lab_tidy_up.py")
    with pytest.MonkeyPatch.context() as patch:
        patch.setitem(sys.modules, module.__name__, module)
        yield module


@pytest.fixture(scope="module")
def tidy_up_plan(tidy_up_demo: ModuleType) -> LabDemonstrationPlan:
    """
    The plan with the scene the demonstration builds by default.
    """
    return LabDemonstrationPlan.built_by(
        tidy_up_demo.LabTidyUpDemonstration(headless=True)
    )


# %% the chips and the milk


def test_the_objects_are_moved_one_after_the_other(
    tidy_up_demo: ModuleType, tidy_up_plan: LabDemonstrationPlan
) -> None:
    """
    The cereal is put away before the chips are taken, and the chips are thrown away
    before the milk is taken.
    """
    world = tidy_up_plan.world
    cereal, chips, milk = (
        world.get_semantic_annotation_by_name(name)
        for name in (
            tidy_up_demo.SceneBody.CEREAL,
            tidy_up_demo.TidyUpBody.CHIPS,
            tidy_up_demo.SceneBody.MILK,
        )
    )

    assert tidy_up_plan.handlings == [
        Handling(PickUpAction, cereal),
        Handling(PlaceAction, cereal),
        Handling(PickUpAction, chips),
        Handling(PlaceAction, chips),
        Handling(PickUpAction, milk),
        Handling(PlaceAction, milk),
    ]


def test_the_chips_are_let_go_of_over_the_middle_of_the_trash_can(
    tidy_up_demo: ModuleType, tidy_up_plan: LabDemonstrationPlan
) -> None:
    """
    The chips are let go of upright over the middle of the opening, their bottom the
    drop clearance above the rim.
    """
    world = tidy_up_plan.world
    chips = world.get_semantic_annotation_by_name(tidy_up_demo.TidyUpBody.CHIPS)
    trash_can = world.get_semantic_annotation_by_name(
        tidy_up_demo.TidyUpBody.TRASH_CAN
    ).root
    trash_box = trash_can.collision.as_bounding_box_collection_in_frame(
        trash_can
    ).bounding_box()

    chips_box = tidy_up_plan.compute_object_box(
        chips, tidy_up_plan.find_place(chips).target_location, trash_can
    )

    assert chips_box.min_z == pytest.approx(
        trash_box.max_z + tidy_up_plan.demonstration.drop_clearance, abs=1e-6
    )
    assert chips_box.center.to_np()[:2] == pytest.approx(
        trash_box.center.to_np()[:2], abs=1e-6
    )


def test_the_milk_is_set_down_on_the_table_where_the_cereal_stood(
    tidy_up_demo: ModuleType, tidy_up_plan: LabDemonstrationPlan
) -> None:
    """
    The milk rests on the table's top, at the spot the cereal was taken from.
    """
    world = tidy_up_plan.world
    milk = world.get_semantic_annotation_by_name(tidy_up_demo.SceneBody.MILK)
    table = world.get_semantic_annotation_by_name(
        tidy_up_demo.SceneBody.DINING_TABLE
    ).root
    table_box = table.collision.as_bounding_box_collection_in_frame(
        table
    ).bounding_box()
    cereal_start = world.transform(tidy_up_plan.cereal.root.global_pose, table).to_np()[
        :2, 3
    ]
    milk_target = tidy_up_plan.find_place(milk).target_location

    milk_box = tidy_up_plan.compute_object_box(milk, milk_target, table)

    assert milk_box.min_z == pytest.approx(table_box.max_z, abs=1e-6)
    assert world.transform(milk_target, table).to_np()[:2, 3] == pytest.approx(
        cereal_start, abs=1e-6
    )


@pytest.mark.parametrize(
    "object_name_in",
    [
        lambda tidy_up_demo: tidy_up_demo.TidyUpBody.CHIPS,
        lambda tidy_up_demo: tidy_up_demo.SceneBody.MILK,
    ],
    ids=["chips", "milk"],
)
def test_the_hand_points_the_way_the_robot_faces_where_it_lets_go(
    tidy_up_demo: ModuleType,
    tidy_up_plan: LabDemonstrationPlan,
    object_name_in: Callable[[ModuleType], str],
) -> None:
    """
    The object is turned so that the hand holding it reaches straight ahead of the
    robot.
    """
    handled_object = tidy_up_plan.world.get_semantic_annotation_by_name(
        object_name_in(tidy_up_demo)
    )
    place = tidy_up_plan.find_place(handled_object)
    object_T_grasp = tidy_up_plan.find_pick_up(handled_object).grasp.grasp_pose.to_np()
    facing = tidy_up_plan.find_last_standing_pose(place).to_np()[:2, 0]

    approach = (place.target_location.to_np() @ object_T_grasp)[:2, 0]

    assert float(approach @ facing) == pytest.approx(1.0)


def test_no_drive_crosses_the_middle_wall(tidy_up_plan: LabDemonstrationPlan) -> None:
    """
    The robot goes round the free end of the middle wall to the trash can and back,
    never straight through it.
    """
    world = tidy_up_plan.world
    wall = (
        world.get_body_by_name(KitchenBody.MIDDLE_WALL)
        .collision.as_bounding_box_collection_in_frame(world.root)
        .bounding_box()
    )
    [robot] = world.get_semantic_annotations_by_type(HSRB)
    stops = [
        robot.root.global_pose.to_np()[:2, 3],
        *(
            step.target_location.to_np()[:2, 3]
            for step in tidy_up_plan.steps
            if isinstance(step, NavigateAction)
        ),
    ]

    for start, end in itertools.pairwise(stops):
        for fraction in np.linspace(0.0, 1.0, 200):
            x, y = start + fraction * (end - start)
            assert not (wall.min_x <= x <= wall.max_x and wall.min_y <= y <= wall.max_y)
