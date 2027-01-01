"""
The HSR, standing before the dishwasher of the kitchen, opens it: it pulls the door ajar
by its handle and pushes it down from the inside.

Run it from this folder, with ROS 2 and the ROS workspace sourced, in MuJoCo or without
physics::

    python demo_open_dishwasher.py --execution mujoco
    python demo_open_dishwasher.py --execution kinematic
"""

# ruff: noqa: E402
from __future__ import annotations

# %% finding the modules of this folder and of the suturo challenge

import sys
from pathlib import Path

# Started from anywhere, the demonstration imports the modules of this folder and the
# perception of the suturo challenge by bare names.
sys.path[:0] = [
    folder
    for folder in map(
        str, [Path(__file__).resolve().parent, Path(__file__).resolve().parents[1]]
    )
    if folder not in sys.path
]

# %% imports

import argparse
from dataclasses import dataclass, field

import numpy as np
from typing_extensions import TYPE_CHECKING

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PhysicallySimulatedPlanExecutor, PlanExecutor
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from coraplex.robot_plans.plan_transformations import WatchThatTheGraspHoldsItsObject
from cramph.composites import Sequence
from cramph.statechart import Statechart
from giskardpy.motion_statechart.tasks.joint_tasks import JointPositionList
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.adapters.multi_sim import ContactCategories, MujocoGeom
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB, HSRBJoint
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Dishwasher,
    Door,
    Floor,
    Handle,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.connection_properties import JointDynamics
from semantic_digital_twin.world_description.world_entity import GravityCompensation

from demo_pick_dishwasher_tab_raw import ExecutionMode
from dishwasher_door import OpenDishwasherAction

if TYPE_CHECKING:
    from cramph.context import ContextExtension, StatechartContext
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.world import World

# %% how the plan is performed in physics


@dataclass(kw_only=True)
class HandlePullingPlanExecutor(PhysicallySimulatedPlanExecutor):
    """
    Performs plans in physics without judging from the width between the fingertips
    whether they hold what they closed on.

    The HSR's coupled finger joints yield in MuJoCo but not in the world model, which
    reads a miss while they hold a thin bar.
    """

    def __post_init__(self) -> None:
        """
        Remove every
        :class:`~coraplex.robot_plans.plan_transformations.WatchThatTheGraspHoldsItsObject`
        from :attr:`plan_adaptations` before the executor is set up.
        """
        self.plan_adaptations = [
            plan_adaptation
            for plan_adaptation in self.plan_adaptations
            if not isinstance(plan_adaptation, WatchThatTheGraspHoldsItsObject)
        ]
        super().__post_init__()


# %% the demonstration


@dataclass(kw_only=True)
class OpenDishwasherDemonstration(RobotDemonstration):
    """
    The HSR parks its arm, opens the dishwasher it stands before and parks its arm
    again.
    """

    ros_node_name: str = "hsr_open_dishwasher_demo"
    """
    Name of the node this demonstration registers.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that opens the dishwasher.
    """

    executor_type: type[PlanExecutor] = HandlePullingPlanExecutor
    """
    The executor running the plan, which by default performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    robot_start: HomogeneousTransformationMatrix3Dimensional = field(
        default_factory=lambda: (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=1.967, y=-0.8, yaw=-np.pi / 2
            )
        )
    )
    """
    Where the simulated HSR stands, its shoulder before the middle of the dishwasher and
    further away than the door reaches.
    """

    hinge_dynamics: JointDynamics = field(
        default_factory=lambda: JointDynamics(dry_friction=2.0, damping=1.0)
    )
    """
    What the hinge of the simulated door resists with.

    Assumed, not measured on a real dishwasher.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, *, world: World) -> bool:
        return bool(
            world.get_semantic_annotations_by_type(semantic_annotation_type=Dishwasher)
        )

    def populate_scene(self, *, world: World) -> None:
        """
        Lets the simulated door of the dishwasher swing freely and stay where it is let
        go of, as the springs of a real one do, instead of falling open.

        .. note::
            The closed door overlaps its case and presses against the cabinet beside it
            in the kitchen's model, which would hold it shut, so the parts of the
            kitchen do not touch each other, only the robot.
        """
        door = self.find_dishwasher_door(world=world)
        with world.modify_world():
            door.root.parent_connection.dynamics = self.hinge_dynamics
            for body in (door.root, door.handle.root):
                body.add_simulator_property(simulator_property=GravityCompensation())
            for body in world.bodies_with_collision:
                for shape in body.collision.shapes:
                    shape.add_simulator_property(
                        simulator_property=MujocoGeom(
                            contact_affinity=ContactCategories.NONE
                        )
                    )

    def acquire_world(self) -> World:
        """
        Obtain the world as
        :meth:`~coraplex.demonstrations.RobotDemonstration.acquire_world` does, in which
        the whole HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        floors = world.get_semantic_annotations_by_type(semantic_annotation_type=Floor)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                rule=AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[floor.root for floor in floors],
                )
            )
        return world

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        return [RobotAccess(robot=robot)]

    @staticmethod
    def find_dishwasher_door(*, world: World) -> Door:
        """
        :param world: The world holding the dishwasher.
        :return: The door of the dishwasher.
        """
        [dishwasher] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=Dishwasher
        )
        [door] = dishwasher.doors
        return door

    @staticmethod
    def create_unrolling_step(*, world: World) -> JointPositionList:
        """
        :param world: The world holding the robot.
        :return: The step unrolling the upper arm, its hand pointing forward, so that
            the elbow keeps bending upwards while the hand passes the edge of the door.
        """
        return JointPositionList(
            goal_state=JointState.from_mapping(
                mapping={
                    world.get_connection_by_name(name=joint): position
                    for joint, position in {
                        HSRBJoint.ARM_FLEX: 0.0,
                        HSRBJoint.ARM_ROLL: 0.0,
                        HSRBJoint.WRIST_FLEX: -np.pi / 2,
                    }.items()
                }
            )
        )

    @staticmethod
    def compute_bar_grasp(
        *, handle: Handle, standing_position: Pose2Dimensional
    ) -> GraspCandidate:
        """
        :param handle: A handle whose bar is as deep as it is high.
        :param standing_position: Where the robot stands.
        :return: The grasp of ``handle`` closest to the robot, drawn back from the
            middle of the handle to its bar, which the fingertips close on.
        """
        [closest] = GraspsByCloseness(
            graspable=handle, standing_position=standing_position, number_of_grasps=1
        )()
        handle_T_grasp = closest.grasp_pose.to_coordinate_change()
        grasp_T_handle = np.linalg.inv(handle_T_grasp.to_np())
        vertices = handle.root.combined_mesh.vertices
        depths, heights = grasp_T_handle[:2, :3] @ vertices.T + grasp_T_handle[:2, 3:]
        return GraspCandidate(
            graspable=handle,
            grasp_pose=(
                handle_T_grasp
                @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    x=np.min(depths) + np.ptp(heights) / 2
                )
            ).pose,
        )

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        """
        Park the arm, open the dishwasher by the bar of its handle and park the arm
        again.
        """
        robot = context.require_extension(extension_type=RobotAccess).robot
        [arm] = robot.all_arms
        grasp = self.compute_bar_grasp(
            handle=self.find_dishwasher_door(world=context.world).handle,
            standing_position=Pose2Dimensional.from_pose(pose=robot.root.global_pose),
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=[arm]),
                    self.create_unrolling_step(world=context.world),
                    OpenDishwasherAction(grasp_candidate=grasp, arm=arm),
                    ParkArmsAction(arms=[arm]),
                ]
            )
        )
        return statechart


# %% running the demonstration


def main() -> None:
    """
    Run the demonstration in the simulation the command line of this process states.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--execution",
        type=ExecutionMode,
        choices=[ExecutionMode.PHYSICS_SIMULATION, ExecutionMode.KINEMATIC_SIMULATION],
        default=ExecutionMode.PHYSICS_SIMULATION,
    )
    parser.add_argument("--headless", action="store_true")
    arguments = parser.parse_args()
    demonstration = OpenDishwasherDemonstration(headless=arguments.headless)
    if arguments.execution is ExecutionMode.KINEMATIC_SIMULATION:
        demonstration.executor_type = arguments.execution.executor_type
    demonstration.run()


if __name__ == "__main__":
    main()
