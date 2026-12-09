"""
The HSR looks at the dining table from where it stands, spawns each object its
perception sees there into the world, and picks up the first of them. Only the
perceiving and grasping part, without driving to the table, the shelf or the trash can.

Run it from this folder, on the real HSR with Giskard and RoboKudo running and Giskard
started with this folder on its ``PYTHONPATH``::

    python demo_perceive_grasp_object_available.py
"""

from __future__ import annotations

# %% hiding the old robokudo of ~/robokudo_ws

import sys

# ~/.bashrc puts the old standalone robokudo of ~/robokudo_ws on the path, which
# shadows the robokudo of this repository; drop it, also inside Giskard.
sys.path[:] = [
    path
    for path in sys.path
    if "robokudo_ws/build/robokudo/src" not in path
    and "robokudo_ws/install/robokudo/lib" not in path
]
for module_name in [
    module_name
    for module_name, module in sys.modules.items()
    if module_name.split(".")[0] == "robokudo"
    and "robokudo_ws" in str(vars(module).get("__file__", ""))
]:
    del sys.modules[module_name]

# %% imports

from dataclasses import dataclass  # noqa: E402
from enum import StrEnum  # noqa: E402

from coraplex.robot_plans.actions.core.navigation import NavigateAction  # noqa: E402
from coraplex.robot_plans.actions.core.pick_up import PickUpAction  # noqa: E402
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction  # noqa: E402
from giskardpy.motion_statechart.tasks.cartesian_tasks import HoldPose  # noqa: E402
from semantic_digital_twin.datastructures.definitions import TorsoState  # noqa: E402
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain  # noqa: E402

from demo_perceive_poses import PosePerceivingDemonstration  # noqa: E402
from demo_pick_and_place_m1 import (  # noqa: E402
    Announcement,
    PickAndPlaceDemonstration,
    SeenObject,
)
from hsr_gripper import HsrRealRobotPlanExecutor  # noqa: E402
from speech.say_action import SayAction  # noqa: E402

from coraplex.plans.executors import PlanExecutor  # noqa: E402
from cramph.node import StatechartNode  # noqa: E402
from krrood_spatial_math.spatial_types import Pose2D  # noqa: E402
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate  # noqa: E402
from semantic_digital_twin.robots.robot_parts import Arm  # noqa: E402
from semantic_digital_twin.collision_checking.collision_matrix import (  # noqa: E402
    CollisionRule,
)
from semantic_digital_twin.collision_checking.collision_rules import (  # noqa: E402
    AllowCollisionRule,
)
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable  # noqa: E402
from semantic_digital_twin.world import World  # noqa: E402

# %% what the robot says


class GraspingAnnouncement(StrEnum):
    """
    What the HSR says about the objects it looks for on the dining table.
    """

    NOTHING_PERCEIVED = "I didn't perceive anything."
    """
    When the robot sees no object on the dining table, before it stops.
    """


# %% picking up without driving


@dataclass(kw_only=True)
class AllowCollisionWithPickedObject(AllowCollisionRule):
    """
    Removes all collision checks that include the object being picked up, so the wrist
    may come close to an object deeper than the fingers reach into it.
    """

    graspable: IsGraspable
    """
    The object being picked up.
    """

    def _update(self, world: World) -> None:
        self.allowed_collision_bodies = {self.graspable.root}


@dataclass(eq=False, repr=False, kw_only=True)
class BaseHoldingPickUpAction(PickUpAction):
    """
    A :class:`PickUpAction` that lets the robot touch the object it picks up, and whose
    lift holds the base where it stands, also for a robot that moves its whole body, so
    the object rises straight up.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        return [
            *super().create_temporary_collision_rules(),
            AllowCollisionWithPickedObject(graspable=self.grasp_candidate.graspable),
        ]

    def create_steps(self) -> list[StatechartNode]:
        *grasping_steps, lift = super().create_steps()
        lift.add_node(
            node=HoldPose(
                name="hold base while lifting",
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.root
                ),
            )
        )
        return [*grasping_steps, lift]


# %% the demonstration


@dataclass(kw_only=True)
class AvailableObjectGraspingDemonstration(PosePerceivingDemonstration):
    """
    The HSR looks at the dining table, spawns each object it sees there as
    :class:`PosePerceivingDemonstration` does, and picks up the first of them.
    """

    ros_node_name: str = "hsr_perceive_grasp_object_available_demo"
    """
    Name of the node this demonstration registers.
    """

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
        Unlike :meth:`PickAndPlaceDemonstration.create_taking_steps`, lifts the object
        with :class:`BaseHoldingPickUpAction`, parks the arm right after, before driving
        back, and lowers the torso only once it stands at ``backing_away_pose``.
        """
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=standing_pose),
            SayAction(sentence=Announcement.PICKING_UP.about(object_name=object_name)),
            BaseHoldingPickUpAction(
                grasp_candidate=grasp,
                arm=arm,
                position_threshold=self.grasp_position_threshold,
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=backing_away_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def perform_plan(self, world: World) -> None:
        """
        Looks at the dining table as :meth:`RobotDemonstration.perform_plan` does, then
        spawns each object the robot sees there and picks up the first of them, or says
        that it perceived nothing and stops if it sees no object.
        """
        super(PickAndPlaceDemonstration, self).perform_plan(world)
        seen_table_objects = self.perceive_table_objects(world=world)
        if not seen_table_objects:
            self.execute_steps(
                world=world,
                steps=[
                    SayAction(sentence=GraspingAnnouncement.NOTHING_PERCEIVED.value)
                ],
            )
            return
        grasped, *_ = seen_table_objects
        self.ros_node.get_logger().info(
            f"Picking up the {grasped.seen_object.class_name}."
        )
        self.take_table_object(
            world=world,
            table_object=grasped.world_object,
            object_name=grasped.seen_object.spoken_class_name,
        )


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
    :return: The world the HSR picked up the object in.
    """
    return AvailableObjectGraspingDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_perceive_grasp_object_available

    demo_perceive_grasp_object_available.main()
