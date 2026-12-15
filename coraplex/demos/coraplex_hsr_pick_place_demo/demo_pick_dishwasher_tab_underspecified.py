"""
The pick-up of :mod:`demo_pick_dishwasher_tab_raw` with an underspecified grasp: the
plan states only that the tab is picked up by one of its grasps, and which one is chosen
while the plan runs.

Run it from this folder, in MuJoCo, without physics or on the real HSR::

    python demo_pick_dishwasher_tab_underspecified.py --execution mujoco
    python demo_pick_dishwasher_tab_underspecified.py --execution kinematic
    python demo_pick_dishwasher_tab_underspecified.py --execution real --talking
"""

# ruff: noqa: E402
from __future__ import annotations

# %% finding the modules of this folder and of the suturo challenge

import sys
from pathlib import Path

# Started from anywhere or imported by Giskard, the demos import each other and the
# shared modules of the suturo challenge, such as hsr_gripper, by their bare names.
sys.path[:0] = [
    folder
    for folder in map(
        str,
        [
            Path(__file__).resolve().parent,
            Path(__file__).resolve().parents[1] / "suturo_pick_and_place_challenge",
        ],
    )
    if folder not in sys.path
]

# %% imports

from dataclasses import dataclass

from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from krrood.entity_query_language.factories import a, variable, variable_from
from krrood_spatial_math.spatial_types import Pose2D
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.world import World

from demo_pick_dishwasher_tab_raw import (
    DishwasherTabRawDemonstration,
    RawDemoBody,
    TabAnnouncement,
)
from demo_initialize import BaseHoldingPickUpAction, ExecutionMode, RunParameters

# %% the demonstration


@dataclass(kw_only=True)
class UnderspecifiedGraspDemonstration(DishwasherTabRawDemonstration):
    """
    :class:`DishwasherTabRawDemonstration`, leaving the grasp to be chosen among all
    grasps the tab offers, the closest to the robot first.
    """

    ros_node_name: str = "hsr_dishwasher_tab_underspecified_demo"

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Park the arm, raise the torso, take the tab by whichever grasp succeeds, park
        the arm with it and lower the torso.
        """
        world = context.world
        tab = world.get_semantic_annotation_by_name(RawDemoBody.DISHWASHER_TAB.value)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        # A variable, so the grasps are ranked from where the robot stands when the
        # statement is grounded.
        where_the_robot_stands = variable(
            Pose2D, domain=[Pose2D(reference_frame=robot.root)]
        )
        pick_up = a(BaseHoldingPickUpAction)(
            grasp_candidate=variable_from(
                GraspsByCloseness(
                    graspable=tab,
                    standing_position=where_the_robot_stands,
                    number_of_grasps=None,
                )
            ),
            arm=arm,
            position_threshold=self.grasp_position_threshold,
            approach_clearance=self.approach_clearance,
        )
        return self.build_sequence_statechart(
            context=context,
            steps=[
                ParkArmsAction(arms=[arm]),
                MoveTorsoAction(torso_state=TorsoState.HIGH),
                *self.create_saying_steps(sentence=TabAnnouncement.PICKING_UP.value),
                pick_up,
                ParkArmsAction(arms=[arm]),
                MoveTorsoAction(torso_state=TorsoState.LOW),
            ],
        )


# %% running the demonstration


def main(
    execution: ExecutionMode = ExecutionMode.PHYSICS_SIMULATION,
    talking: bool = False,
    perception: bool = False,
    headless: bool = False,
    collision_avoidance: bool = True,
    scene_joints_movable: bool = False,
) -> World:
    """
    Run the demonstration.

    :param execution: What performs the plan: MuJoCo, no physics, or the real robot.
    :param talking: Whether the robot says what it is about to do.
    :param perception: Not supported by this demonstration.
    :param headless: Whether MuJoCo runs without a window.
    :param collision_avoidance: Whether the motions avoid collisions.
    :param scene_joints_movable: Whether the furniture's joints can move.
    :return: The world the HSR picked up the tab in.
    """
    parameters = RunParameters(
        execution=execution,
        talking=talking,
        perception=perception,
        headless=headless,
        collision_avoidance=collision_avoidance,
        scene_joints_movable=scene_joints_movable,
    )
    return UnderspecifiedGraspDemonstration.from_parameters(parameters=parameters).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_underspecified

    demo_pick_dishwasher_tab_underspecified.main(
        **vars(RunParameters.from_command_line())
    )
