"""
The HSR looks at the dining table from where it stands, spawns each object its
perception sees there into the world, picks up the first of them, and puts it back down
where it stood.

Run it from this folder, on the real HSR with Giskard and RoboKudo running and Giskard
started with this folder and the robokudo filter on its ``PYTHONPATH``::

    python demo_perceive_grasp_and_place_back.py
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
    ParkArmsAction,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState

from demo_perceive_grasp_object_available import (
    AvailableObjectGraspingDemonstration,
    BaseHoldingPickUpAction,
)
from hsr_gripper import HsrRealRobotPlanExecutor
from speech.say_action import SayAction

from coraplex.plans.executors import PlanExecutor
from cramph.composites import Parallel, Sequence
from cramph.node import StatechartNode
from giskardpy.motion_statechart.tasks.collision_avoidance import (
    UpdateTemporaryCollisionRules,
)
from krrood_spatial_math.spatial_types import Pose2D
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.world import World

# %% what the robot says


class PlacingBackAnnouncement(StrEnum):
    """
    What the HSR says right before it puts the object it holds back down, with
    ``{object_name}`` filled in with the spoken name of the object.
    """

    PUTTING_BACK = "I will put the {object_name} back."
    """
    Before the HSR sets the object down where it picked it up.
    """

    def about(self, *, object_name: str) -> str:
        """
        :param object_name: The spoken name of the object the robot puts back.
        :return: The announcement about ``object_name``.
        """
        return self.format(object_name=object_name)


# %% the demonstration


@dataclass(kw_only=True)
class PlacingBackDemonstration(AvailableObjectGraspingDemonstration):
    """
    The HSR picks up the first object it sees on the dining table as
    :class:`AvailableObjectGraspingDemonstration` does, then puts it back down where it
    stood.
    """

    ros_node_name: str = "hsr_perceive_grasp_and_place_back_demo"
    """
    Name of the node this demonstration registers.
    """

    def create_table_viewing_steps(self, *, world: World) -> list[StatechartNode]:
        """
        Unlike :meth:`TableViewingDemonstration.create_table_viewing_steps`, lowers the
        torso before anything else.
        """
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            *super().create_table_viewing_steps(world=world),
        ]

    def create_taking_steps(
        self,
        *,
        standing_pose: Pose2D,
        backing_away_pose: Pose2D,
        grasp: GraspCandidate,
        arm: Arm,
        object_name: str,
    ) -> list[StatechartNode]:
        """
        Extends :meth:`AvailableObjectGraspingDemonstration.create_taking_steps` by
        raising the torso high right before the pick-up, and afterwards by driving back
        to ``standing_pose``, saying what it puts back, raising the torso, carrying the
        object to where the pick-up lifted it to, setting it down at the pose it was
        picked up from, parking the arm, driving back to ``backing_away_pose`` and
        lowering the torso.

        The carrying keeps the object and the gripper clear of the table, which the
        :class:`PlaceAction` does not, since it lets the gripper and what it holds touch
        anything. From the pick-up until the object is set down, the robot may touch the
        object, which the wrist reaches into when the gripper holds it.
        """
        graspable = grasp.graspable
        original_pose = graspable.root.global_pose
        taking_steps = super().create_taking_steps(
            standing_pose=standing_pose,
            backing_away_pose=backing_away_pose,
            grasp=grasp,
            arm=arm,
            object_name=object_name,
        )
        [(pick_up_index, pick_up)] = [
            (index, step)
            for index, step in enumerate(taking_steps)
            if isinstance(step, BaseHoldingPickUpAction)
        ]
        taking_steps.insert(pick_up_index, MoveTorsoAction(torso_state=TorsoState.HIGH))
        lifted_tool_pose = pick_up.grasp_pose_sequence(
            reference_T_grasp=grasp.grasp_pose,
            end_effector=arm.end_effector,
            grasp_candidate=grasp,
        ).retreat
        world = graspable.root._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        holding_steps = [
            *taking_steps[pick_up_index + 1 :],
            NavigateAction(planar_goal_pose=standing_pose),
            SayAction(
                sentence=PlacingBackAnnouncement.PUTTING_BACK.about(
                    object_name=object_name
                )
            ),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            FollowToolCenterPointPathAction(
                arm=arm,
                target_locations=PoseTrajectory(
                    poses=[world.transform(lifted_tool_pose, world.root)]
                ),
            ),
            PlaceAction(arm=arm, graspable=graspable, goal_pose=original_pose),
        ]
        return [
            *taking_steps[: pick_up_index + 1],
            Parallel(
                nodes=[
                    Sequence(nodes=holding_steps),
                    UpdateTemporaryCollisionRules(
                        temporary_rules=[
                            AllowCollisionBetweenGroups(
                                body_group_a=list(robot.bodies_with_collision),
                                body_group_b=[graspable.root],
                            )
                        ]
                    ),
                ]
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=backing_away_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = HsrRealRobotPlanExecutor,
    collision_avoidance: bool = True,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR put the object back in.
    """
    return PlacingBackDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_perceive_grasp_and_place_back

    demo_perceive_grasp_and_place_back.main()
