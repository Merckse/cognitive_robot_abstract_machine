"""
The table-to-shelf pick and place of ``demo_pick_and_place_shelf_better-raw.py`` with an
underspecified grasp: which grasp takes the object is chosen while the plan runs.

Run it from this folder, in MuJoCo, without physics or on the real HSR::

    python demo_pick_and_place_shelf_underspecified.py --execution mujoco
    python demo_pick_and_place_shelf_underspecified.py --execution kinematic
    python demo_pick_and_place_shelf_underspecified.py --execution real --talking --perception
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

import importlib
from dataclasses import dataclass

import numpy as np

from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.base import Action
from coraplex.robot_plans.actions.core.placing import PlaceAction
from cramph.composites import Parallel, StatementNode
from cramph.node import StatechartNode
from krrood.entity_query_language.factories import a, variable, variable_from
from krrood.entity_query_language.predicate import RenderedFields, SymbolicFunction
from krrood.entity_query_language.query.match import Match
from krrood.entity_query_language.verbalization.fragments.base import (
    VerbalizationFragment,
)
from krrood.entity_query_language.verbalization.vocabulary.parts_of_speech import (
    FunctionVerbalizationTemplates,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.robots.robot_parts import Arm, EndEffector
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.world import World

from demo_initialize import BaseHoldingPickUpAction, ExecutionMode, RunParameters

# The hyphen in the file's name rules out an import statement.
shelf_demonstration = importlib.import_module("demo_pick_and_place_shelf_better-raw")

# %% the place of a grasp chosen while the plan runs


@dataclass(kw_only=True, eq=False)
class ShelfPoseForHeldGrasp(SymbolicFunction):
    """
    Where to put the held object so that the hand points the way it would have pointed,
    had it taken the object by :attr:`planned_grasp` to :attr:`planned_pose`.
    """

    planned_pose: Pose
    """
    Where the object would be put if it were held by :attr:`planned_grasp`.
    """

    planned_grasp: GraspCandidate
    """
    The grasp :attr:`planned_pose` was computed for.
    """

    end_effector: EndEffector
    """
    The end effector holding the object, whose grip is read when the pose is computed.
    """

    def __call__(self) -> Pose:
        graspable = self.planned_grasp.graspable
        held_grasp = GraspCandidate(
            graspable,
            self.end_effector.body_T_grasp(
                body=graspable.root,
                tool_P_grasp=self.end_effector.tool_P_grasp_when_closed,
            ),
        )
        turn = self.compute_approach_yaw(
            grasp=self.planned_grasp
        ) - self.compute_approach_yaw(grasp=held_grasp)
        return (
            self.planned_pose.homogeneous_matrix
            @ HomogeneousTransformationMatrix.from_xyz_rpy(yaw=turn)
        ).pose

    @staticmethod
    def compute_approach_yaw(*, grasp: GraspCandidate) -> float:
        """
        :param grasp: A grasp on an upright object.
        :return: The yaw of the direction the grasp is approached along, in the frame of
            the object.
        """
        approach_x, approach_y = grasp.grasp_pose.to_np()[:2, 0]
        return float(np.arctan2(approach_y, approach_x))

    @classmethod
    def _verbalization_fragment_(
        cls, *, fields: RenderedFields
    ) -> VerbalizationFragment:
        """
        :param fields: The rendered fragment for each field.
        :return: The noun phrase naming the shelf pose of the given fields.
        """
        return FunctionVerbalizationTemplates.possessive(
            *fields.values(), function_class=cls
        )


# %% the demonstration


@dataclass(kw_only=True)
class UnderspecifiedGraspShelfDemonstration(
    shelf_demonstration.RawPlacingInShelfDemonstration
):
    """
    :class:`RawPlacingInShelfDemonstration`, leaving the grasp to be chosen among all
    grasps the object offers, the closest to the robot first.
    """

    ros_node_name: str = "hsr_pick_and_place_shelf_underspecified_demo"

    def create_shelving_steps(
        self,
        *,
        table_object: shelf_demonstration.TableObject,
        grasp: GraspCandidate,
        arm: Arm,
        standing_pose: Pose2D,
        backing_away_pose: Pose2D,
    ) -> list[StatechartNode]:
        """
        Differs from :meth:`RawPlacingInShelfDemonstration.create_shelving_steps` in
        picking up and placing by statements grounded while the plan runs; ``grasp``
        only serves as the reference the place is turned from.
        """
        steps = super().create_shelving_steps(
            table_object=table_object,
            grasp=grasp,
            arm=arm,
            standing_pose=standing_pose,
            backing_away_pose=backing_away_pose,
        )
        [pick_up_position] = [
            position
            for position, step in enumerate(steps)
            if isinstance(step, BaseHoldingPickUpAction)
        ]
        steps[pick_up_position] = StatementNode(
            statement=self.describe_pick_up(graspable=table_object.annotation, arm=arm)
        )
        # Parking the arm is a parallel as well, but an action.
        [carrying] = [
            step
            for step in steps
            if isinstance(step, Parallel) and not isinstance(step, Action)
        ]
        holding, _ = carrying.nodes
        holding.nodes[-1] = StatementNode(
            statement=self.describe_place(
                planned_place=holding.nodes[-1], planned_grasp=grasp
            )
        )
        return steps

    def describe_pick_up(self, *, graspable: IsGraspable, arm: Arm) -> Match:
        """
        :param graspable: The object to take.
        :param arm: The arm that takes it.
        :return: The pick-up by any grasp of ``graspable``, the closest to where the
            robot stands when the statement is grounded first.
        """
        # A variable, so the grasps are ranked when the statement is grounded.
        where_the_robot_stands = variable(
            Pose2D, domain=[Pose2D(reference_frame=arm._robot.root)]
        )
        return a(BaseHoldingPickUpAction)(
            grasp_candidate=variable_from(
                GraspsByCloseness(
                    graspable=graspable,
                    standing_position=where_the_robot_stands,
                    number_of_grasps=None,
                )
            ),
            arm=arm,
            position_threshold=self.grasp_position_threshold,
        )

    def describe_place(
        self, *, planned_place: PlaceAction, planned_grasp: GraspCandidate
    ) -> Match:
        """
        :param planned_place: The place of an object held by ``planned_grasp``.
        :param planned_grasp: The grasp ``planned_place`` was computed for.
        :return: The place of the same object by whatever grasp the arm has on it when
            the statement is grounded.
        """
        end_effector = planned_place.arm.end_effector
        return a(PlaceAction)(
            arm=planned_place.arm,
            graspable=planned_place.graspable,
            goal_pose=ShelfPoseForHeldGrasp(
                planned_pose=planned_place.goal_pose,
                planned_grasp=planned_grasp,
                # A variable, so the grip is read when the statement is grounded.
                end_effector=variable(type(end_effector), domain=[end_effector]),
            ),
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
    :param perception: Whether the robot looks for the object it takes.
    :param headless: Whether MuJoCo runs without a window.
    :param collision_avoidance: Whether the motions avoid collisions.
    :param scene_joints_movable: Whether the furniture's joints can move.
    :return: The world the HSR put the object into the cupboard in.
    """
    parameters = RunParameters(
        execution=execution,
        talking=talking,
        perception=perception,
        headless=headless,
        collision_avoidance=collision_avoidance,
        scene_joints_movable=scene_joints_movable,
    )
    return UnderspecifiedGraspShelfDemonstration.from_parameters(
        parameters=parameters
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_and_place_shelf_underspecified

    demo_pick_and_place_shelf_underspecified.main(
        **vars(RunParameters.from_command_line())
    )
