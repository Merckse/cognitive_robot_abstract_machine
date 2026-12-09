"""
Driving the gripper of the real HSR through the action servers of its gripper
controller, which Giskard's velocity interface of the HSR does not command.

.. note:: Importing this module needs ``tmc_control_msgs`` from the robot's ROS
    workspace.
"""

from __future__ import annotations

import logging
import time
from abc import ABC
from dataclasses import dataclass, field
from enum import StrEnum

from rclpy.task import Future
from tmc_control_msgs.action import GripperApplyEffort, GripperSetDistance

from coraplex.pumas_navigation import PumasPlanExecutor
from coraplex.plans.plan_transformation import ConfigurationTransformation
from coraplex.robot_plans.mixins import OperatesGripper
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.action_servers import ActionServerTask
from giskardpy.motion_statechart.tasks.gripper import (
    MoveFingers,
    MovesGripperToConfiguration,
)
from krrood.patterns.called_positionally import called_positionally
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.datastructures.robots.gripper_configuration import (
    GripperConfiguration,
)
from semantic_digital_twin.robots.hsrb import HSRB

logger = logging.getLogger(__name__)

# %% the action servers of the HSR's gripper controller


class HsrGripperActionServer(StrEnum):
    """
    The action servers of the real HSR's gripper controller.
    """

    GRASP = "/gripper_controller/grasp"
    """
    Closes the fingers with an effort until they stall on an object or their limit.
    """

    SET_DISTANCE = "/gripper_controller/set_distance"
    """
    Moves the fingertips to a distance from each other.
    """


# %% driving the gripper through those servers


@dataclass(eq=False, repr=False, kw_only=True)
class HsrGripperActionServerTask(ActionServerTask, MovesGripperToConfiguration, ABC):
    """
    A task that drives the real HSR's gripper through one of its action servers, done
    once the server answers with a result.
    """

    _goal_accepted: bool = field(init=False, default=False)
    """
    Whether the server accepted the goal last sent.
    """

    _done: bool = field(init=False, default=False)
    """
    Whether the server answered the goal last sent, by rejecting it or with a result.
    """

    @classmethod
    def create_gripper_goal(
        cls,
        *,
        configuration: GripperConfiguration,
        finger_stall_minimum_time: float | None = None,
        tolerate_finger_stall: bool = False,
    ) -> StatechartNode:
        """
        Differs from :meth:`MovesGripperToConfiguration.create_gripper_goal` in closing
        the gripper through :attr:`HsrGripperActionServer.GRASP` and opening it through
        :attr:`HsrGripperActionServer.SET_DISTANCE`. Any other configuration is reached
        as :meth:`MoveFingers.create_gripper_goal` reaches it.
        """
        state_type = configuration.joint_state.state_type
        if state_type == GripperState.CLOSE:
            return HsrGripperClosingTask(action_topic=HsrGripperActionServer.GRASP)
        if state_type == GripperState.OPEN:
            return HsrGripperOpeningTask(
                action_topic=HsrGripperActionServer.SET_DISTANCE
            )
        return MoveFingers.create_gripper_goal(
            configuration=configuration,
            finger_stall_minimum_time=finger_stall_minimum_time,
            tolerate_finger_stall=tolerate_finger_stall,
        )

    @called_positionally
    def goal_response_callback(self, future: Future) -> None:
        """
        Differs from :meth:`ActionServerTask.goal_response_callback` in recording
        whether the server accepted the goal.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            logger.error(f"{self.action_topic} rejected the gripper goal")
            self._goal_accepted = False
            self._done = True
            return
        self._goal_accepted = True
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    @called_positionally
    def result_callback(self, future: Future) -> None:
        """
        Differs from :meth:`ActionServerTask.result_callback` in marking the goal as
        answered.
        """
        super().result_callback(future)
        self._done = True
        logger.info(f"{self.action_topic} answered {self._result.result}")

    def on_tick(self) -> ObservationStateValue:
        """
        :return: ``TRUE`` once the server answered with a result, ``FALSE`` once it
            rejected the goal, and ``UNKNOWN`` until it answered.
        """
        if not self._done:
            return ObservationStateValue.UNKNOWN
        if not self._goal_accepted:
            return ObservationStateValue.FALSE
        return ObservationStateValue.TRUE


@dataclass(eq=False, repr=False, kw_only=True)
class HsrGripperClosingTask(HsrGripperActionServerTask):
    """
    Closes the real HSR's gripper with :attr:`effort`, until the fingers stall on the
    object between them or on their limit.
    """

    message_type: type[GripperApplyEffort] = field(
        default=GripperApplyEffort, kw_only=True
    )
    """
    The action interface of :attr:`HsrGripperActionServer.GRASP`.
    """

    effort: float = -0.1
    """
    The effort the fingers close with, negative to close, in the units of the HSR's
    gripper controller.
    """

    minimum_closing_time: float = 2.0
    """
    How long the fingers are given to close on the object before the grasp counts as
    done, in seconds, since the server answers before the fingers stop.
    """

    _start_time: float | None = field(init=False, default=None)
    """
    When the goal was sent, on the monotonic clock.
    """

    def build_action_goal(self) -> None:
        self._action_goal = GripperApplyEffort.Goal(effort=self.effort)
        self._goal_accepted = False
        self._done = False

    def on_start(self) -> None:
        """
        Differs from :meth:`ActionServerTask.on_start` in noting when the goal was sent.
        """
        self._start_time = time.monotonic()
        super().on_start()

    def on_tick(self) -> ObservationStateValue:
        """
        Differs from :meth:`HsrGripperActionServerTask.on_tick` in also waiting
        :attr:`minimum_closing_time` after the goal was sent.
        """
        observation = super().on_tick()
        if observation != ObservationStateValue.TRUE:
            return observation
        if time.monotonic() - self._start_time < self.minimum_closing_time:
            return ObservationStateValue.UNKNOWN
        return ObservationStateValue.TRUE


@dataclass(eq=False, repr=False, kw_only=True)
class HsrGripperOpeningTask(HsrGripperActionServerTask):
    """
    Opens the real HSR's gripper until its fingertips are :attr:`fingertip_distance`
    apart.
    """

    message_type: type[GripperSetDistance] = field(
        default=GripperSetDistance, kw_only=True
    )
    """
    The action interface of :attr:`HsrGripperActionServer.SET_DISTANCE`.
    """

    fingertip_distance: float = 0.12
    """
    How far apart the fingertips are once the gripper is open, in meters.
    """

    def build_action_goal(self) -> None:
        self._action_goal = GripperSetDistance.Goal(distance=self.fingertip_distance)
        self._goal_accepted = False
        self._done = False


# %% the plan transformation


@dataclass
class DriveHsrGripperThroughItsActionServers(
    ConfigurationTransformation[OperatesGripper]
):
    """
    Opens and closes the real HSR's gripper through the action servers of its gripper
    controller, instead of with goals for its finger joints.
    """

    def is_applicable(self, plan_node: OperatesGripper) -> bool:
        return isinstance(plan_node.robot, HSRB)

    def apply(self, plan_node: OperatesGripper) -> None:
        plan_node.gripper_goal_type = HsrGripperActionServerTask


# %% the executor of the real HSR


@dataclass(kw_only=True)
class HsrRealRobotPlanExecutor(PumasPlanExecutor):
    """
    Differs from :class:`~coraplex.pumas_navigation.PumasPlanExecutor` in opening and
    closing the real HSR's gripper through its action servers, see
    :class:`DriveHsrGripperThroughItsActionServers`.
    """

    def __post_init__(self) -> None:
        """
        Puts :class:`DriveHsrGripperThroughItsActionServers` before the other plan
        adaptations, which the plan's rewriting takes over when the executor is set up.
        """
        self.plan_adaptations = [
            DriveHsrGripperThroughItsActionServers(),
            *self.plan_adaptations,
        ]
        super().__post_init__()
