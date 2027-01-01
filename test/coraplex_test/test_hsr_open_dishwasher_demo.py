"""
Tests for the HSR opening the dishwasher of the kitchen by its handle and from the
inside.
"""

from __future__ import annotations

import importlib
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest
from typing_extensions import TYPE_CHECKING

from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.robots.hsrb import HSRB

from ..pytest_environment import runs_in_continuous_integration

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.semantic_annotations import Door

pytestmark = pytest.mark.skipif(
    not HSRB.is_description_installed(),
    reason="The description of the HSR is not installed",
)

# %% the demo, loaded from its folder


@pytest.fixture(scope="module")
def dishwasher_demo() -> ModuleType:
    """
    The module of the demo that opens the dishwasher.
    """
    folder = (
        Path(__file__).parents[2]
        / "coraplex"
        / "demos"
        / "suturo_pick_and_place_challenge"
        / "pick_place"
    )
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(str(folder))
        return importlib.import_module("demo_open_dishwasher")


@pytest.fixture(scope="module")
def dishwasher_door(dishwasher_demo: ModuleType) -> ModuleType:
    """
    The module of the actions that open a dishwasher.
    """
    return importlib.import_module("dishwasher_door")


@pytest.fixture(scope="module")
def door(dishwasher_demo: ModuleType) -> Door:
    """
    The closed door of the dishwasher in the demo's kitchen, without a robot.
    """
    demonstration = dishwasher_demo.OpenDishwasherDemonstration(headless=True)
    return demonstration.find_dishwasher_door(world=demonstration.build_scene())


# %% where the hand is around the door


def test_swing_leads_along_the_door_to_its_handle(
    dishwasher_door: ModuleType, door: Door
) -> None:
    """
    The handle lies on the x axis of the swing, as far from the hinge as the swing says.
    """
    swing = dishwasher_door.DoorSwing(handle=door.handle)

    swing_P_handle = np.linalg.inv(swing.door_T_swing.to_np()) @ swing.door_P_handle

    assert swing_P_handle == pytest.approx(
        np.array([swing.handle_distance, 0.0, 0.0, 1.0]), abs=1e-6
    )


def test_opening_door_moves_away_from_where_it_closes(
    dishwasher_door: ModuleType, door: Door
) -> None:
    """
    The z axis of the swing points where the door closes, so an opening door turns
    against it.
    """
    opening_angle = 0.1
    swing = dishwasher_door.DoorSwing(handle=door.handle)
    world = door.root._world
    closed_swing_T_root = np.linalg.inv(
        world.compute_forward_kinematics_np(root=world.root, tip=door.root)
        @ swing.door_T_swing.to_np()
    )

    with world.reset_state_context():
        swing.hinge.position = opening_angle
        world.notify_state_change()
        root_P_handle = world.compute_forward_kinematics_np(
            root=world.root, tip=door.handle.root
        )[:, 3]

    assert (closed_swing_T_root @ root_P_handle)[2] == pytest.approx(
        -np.sin(opening_angle) * swing.handle_distance, abs=1e-6
    )


@pytest.mark.parametrize("closing_angle", [-0.3, 0.0, 0.3])
def test_hand_points_at_the_hinge_from_its_side_of_the_door(
    dishwasher_door: ModuleType, door: Door, closing_angle: float
) -> None:
    """
    An untilted hand approaches the hinge from as far away and from the side of the door
    that its spot states.
    """
    swing = dishwasher_door.DoorSwing(handle=door.handle)
    spot = dishwasher_door.HandSpotAroundHinge(
        handle_distance_factor=1.4, closing_angle=closing_angle
    )

    swing_T_hand = (
        np.linalg.inv(swing.door_T_swing.to_np())
        @ swing.compute_hand_pose(spot=spot).to_np()
    )

    away_from_hinge = np.array([np.cos(closing_angle), 0.0, np.sin(closing_angle)])
    assert swing_T_hand[:3, 3] == pytest.approx(
        spot.handle_distance_factor * swing.handle_distance * away_from_hinge, abs=1e-6
    )
    assert swing_T_hand[:3, 0] == pytest.approx(-away_from_hinge, abs=1e-6)


def test_bar_grasp_is_inside_the_handle(
    dishwasher_demo: ModuleType, door: Door
) -> None:
    """
    The fingertips close on the bar of the handle and not on the gap behind it.
    """
    demonstration = dishwasher_demo.OpenDishwasherDemonstration
    grasp = demonstration.compute_bar_grasp(
        handle=door.handle,
        standing_position=Pose2Dimensional.from_xy_yaw(
            x=1.967, y=-0.8, yaw=-np.pi / 2, reference_frame=door.root._world.root
        ),
    )

    handle_P_grasp = grasp.grasp_pose.to_np()[:3, 3]

    assert door.handle.root.combined_mesh.contains([handle_P_grasp]).tolist() == [True]


# %% opening the dishwasher


def test_door_ends_open_without_physics(dishwasher_demo: ModuleType) -> None:
    """
    The robot reaches every pose of the plan, and the door ends at the limit of its
    hinge.
    """
    demonstration = dishwasher_demo.OpenDishwasherDemonstration(
        headless=True, executor_type=KinematicallySimulatedPlanExecutor
    )

    world = demonstration.run()

    hinge = demonstration.find_dishwasher_door(world=world).root.parent_connection
    assert hinge.position == pytest.approx(hinge.dof.limits.upper.position, abs=0.02)


@pytest.mark.skipif(
    not runs_in_continuous_integration(), reason="MuJoCo tests only run in CI"
)
def test_door_ends_open_in_physics(dishwasher_demo: ModuleType) -> None:
    """
    The fingers hold the handle and the hand pushes the door by contact alone.
    """
    demonstration = dishwasher_demo.OpenDishwasherDemonstration(headless=True)

    world = demonstration.run()

    hinge = demonstration.find_dishwasher_door(world=world).root.parent_connection
    assert hinge.position == pytest.approx(hinge.dof.limits.upper.position, abs=0.02)
