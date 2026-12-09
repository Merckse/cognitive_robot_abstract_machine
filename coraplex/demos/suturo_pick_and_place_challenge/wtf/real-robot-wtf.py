"""
A quick check of the real HSR's body: it turns on the spot to localize, drives a little
forward, looks left and right, moves its torso high and moves each arm joint while it is
up, opens and closes its gripper, says a sentence, and goes back to its start
configuration.

Run it from this folder, with the demo folder on the path for :mod:`hsr_gripper` and
:mod:`speech`::

    PYTHONPATH=..:$PYTHONPATH python real-robot-wtf.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from typing_extensions import TYPE_CHECKING

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.robot_plans.actions.core.navigation import (
    LocalizeAction,
    LookAtAction,
    NavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
    SetGripperAction,
)
from cramph.composites import Sequence
from cramph.statechart import Statechart
from demos.suturo_pick_and_place_challenge.speech.say_action import SayAction
from giskardpy.motion_statechart.tasks.joint_tasks import JointPositionList
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import (
    GripperState,
    StaticJointState,
    TorsoState,
)
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB, HSRBJoint
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification

from coraplex.plans.executors import PlanExecutor, RealRobotPlanExecutor
from cramph.context import ContextExtension, StatechartContext
from cramph.node import StatechartNode
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import (
    ActiveConnection1DOF,
)

# %% the demonstration


@dataclass(kw_only=True)
class RealRobotBodyCheckDemonstration(RobotDemonstration):
    """
    The HSR looks straight ahead, turns on the spot to localize, drives
    :attr:`driving_distance` forward, looks
    :attr:`look_angle` to the left and to the right, raises its torso and moves each arm
    joint by :attr:`arm_joint_offset` and back, lowers its torso, opens and closes its
    gripper, says :attr:`test_sentence`, and goes back to its start configuration: arm
    parked, torso low and head looking straight ahead.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot whose body is checked.
    """

    ros_node_name: str = "hsr_real_robot_body_check"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = RealRobotPlanExecutor
    """
    The executor running the plan, which drives the real HSR.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(x=0, y=0)
    )
    """
    Where the HSR stands before the plan begins, when it is simulated.
    """

    driving_distance: float = 0.05
    """
    How far the base drives forward from where the robot stands, in meters.
    """

    look_angle: float = np.deg2rad(50.0)
    """
    How far the robot looks to each side of straight ahead, in radians.
    """

    look_distance: float = 1.0
    """
    How far in front of the base the robot looks, in meters.
    """

    look_height: float = 1.0
    """
    How high above the base the robot looks, in meters.
    """

    look_ahead_distance: float = 10.0
    """
    How far ahead of the base the point lies that the robot looks at to look the way it
    would drive, in meters.
    """

    arm_joint_offset: float = 0.3
    """
    How far each arm joint moves away from its park position, in radians, towards the
    side of its range that has more room.
    """

    test_sentence: str = "I am AAAALIVE, you have created a monster!."
    """
    What the robot says to check its speech engine, in English.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(Floor))

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        robot = context.require_extension(extension_type=RobotAccess).robot
        [arm] = robot.all_arms
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    self.create_look_ahead_step(robot=robot),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    ParkArmsAction(arms=robot.all_arms),
                    LocalizeAction(threshold=0.05, sweep_count=1),
                    NavigateAction(
                        planar_goal_pose=self.compute_driving_goal(robot=robot)
                    ),
                    *[
                        LookAtAction(
                            look_target=self.compute_look_target(
                                robot=robot, yaw=yaw
                            )
                        )
                        for yaw in (self.look_angle, -self.look_angle, 0.0)
                    ],
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    *self.create_arm_joint_steps(arm=arm),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    *self.create_gripper_steps(arm=arm),
                    SayAction(sentence=self.test_sentence),
                    ParkArmsAction(arms=robot.all_arms),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    self.create_head_forward_step(robot=robot),
                ]
            )
        )
        return statechart

    def create_look_ahead_step(self, *, robot: AbstractRobot) -> LookAtAction:
        """
        :param robot: The robot that looks.
        :return: The step pointing the default camera at the point
            :attr:`look_ahead_distance` ahead of the base along its forward axis, level
            with the camera, so the robot looks the way it would drive.
        """
        world = robot._world
        camera = robot.get_default_camera()
        camera_height = world.compute_forward_kinematics_np(robot.root, camera.root)[
            2, 3
        ]
        forward = (
            robot.mobile_base.forward_axis.to_np()[:3].flatten()
            * self.look_ahead_distance
        )
        return LookAtAction(
            look_target=Pose.from_xyz_rpy(
                x=float(forward[0]),
                y=float(forward[1]),
                z=float(camera_height),
                reference_frame=robot.root,
            )
        )

    def create_head_forward_step(self, *, robot: AbstractRobot) -> JointPositionList:
        """
        :param robot: The robot whose head turns.
        :return: The step putting the head's pan and tilt joints at zero, so the head
            faces the way the body faces, whatever lies in front of it.
        """
        world = robot._world
        return JointPositionList(
            goal_state=JointState.from_mapping(
                mapping={
                    world.get_connection_by_name(joint_name): 0.0
                    for joint_name in (HSRBJoint.HEAD_PAN, HSRBJoint.HEAD_TILT)
                }
            )
        )

    def compute_driving_goal(self, *, robot: AbstractRobot) -> Pose2D:
        """
        :param robot: The robot that drives.
        :return: Where the base stands :attr:`driving_distance` ahead of where it stands
            when the drive starts, facing the same way, relative to the base.
        """
        return Pose2D.from_pose(
            Pose.from_xyz_rpy(
                x=self.driving_distance, reference_frame=robot.root
            )
        )

    def compute_look_target(self, *, robot: AbstractRobot, yaw: float) -> Pose:
        """
        :param robot: The robot that looks.
        :param yaw: How far to the left of straight ahead the robot looks, in radians.
        :return: The point :attr:`look_distance` away from the base in the direction
            ``yaw`` and :attr:`look_height` above it, in the world frame as the base
            stands now.
        """
        base = robot.mobile_base.root
        world = base._world
        return world.transform(
            Pose.from_xyz_rpy(
                x=self.look_distance * np.cos(yaw),
                y=self.look_distance * np.sin(yaw),
                z=self.look_height,
                reference_frame=base,
            ),
            world.root,
        )

    def create_arm_joint_steps(self, *, arm: Arm) -> list[StatechartNode]:
        """
        :param arm: The arm whose joints move.
        :return: For each joint of ``arm`` in turn, the steps moving it to its
            :meth:`compute_arm_joint_test_position` and parking the arm again.
        """
        park_state = arm.get_joint_state_by_type(StaticJointState.PARK)
        steps = []
        for connection, park_position in park_state.items():
            test_position = self.compute_arm_joint_test_position(
                connection=connection, park_position=park_position
            )
            steps.append(
                JointPositionList(
                    goal_state=JointState.from_mapping(
                        mapping={connection: test_position}
                    )
                )
            )
            steps.append(ParkArmsAction(arms=[arm]))
        return steps

    def compute_arm_joint_test_position(
        self, *, connection: ActiveConnection1DOF, park_position: float
    ) -> float:
        """
        :param connection: The arm joint that moves.
        :param park_position: Where the joint stands when the arm is parked.
        :return: The position :attr:`arm_joint_offset` away from ``park_position``
            towards the limit further away, kept within the joint's limits.
        """
        limits = connection.dof.limits
        lower = limits.lower.position
        upper = limits.upper.position
        room_above = np.inf if upper is None else upper - park_position
        room_below = np.inf if lower is None else park_position - lower
        if room_above >= room_below:
            return park_position + min(self.arm_joint_offset, room_above)
        return park_position - min(self.arm_joint_offset, room_below)

    def create_gripper_steps(self, *, arm: Arm) -> list[StatechartNode]:
        """
        :param arm: The arm whose gripper moves.
        :return: The steps opening the gripper of ``arm`` and closing it again.
        """
        return [
            SetGripperAction(
                gripper_configuration=arm.end_effector.default_configuration(
                    gripper_state
                )
            )
            for gripper_state in (GripperState.OPEN, GripperState.CLOSE)
        ]


# %% running the demonstration


def main(executor_type: type[PlanExecutor] = RealRobotPlanExecutor) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the HSR moved in.
    """
    return RealRobotBodyCheckDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
