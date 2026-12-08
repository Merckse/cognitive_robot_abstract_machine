"""
The action in which the robot says a sentence. Kept with the demos for now, until the
same action arrives in coraplex through another team's pull request.

.. note:: Importing this module needs ``tmc_voice_msgs`` from the robot's ROS
    workspace.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from tmc_voice_msgs.action import TalkRequest
from tmc_voice_msgs.msg import Voice

from coraplex.robot_plans.actions.base import GoalAction
from cramph.data_types import ObservationStateValue
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.action_servers import ActionServerTask

# %% the robot's voice


class RobotVoiceTopic(StrEnum):
    """
    The topics of the text-to-speech node that gives the robot its voice.
    """

    SENTENCE_TO_SAY = "/talk_request"
    """
    Sentences with their language, each of which the HSR's speech engine says out loud
    on the robot's speaker.
    """


class RobotVoiceAction(StrEnum):
    """
    The action of the HSR's speech engine that says a sentence and finishes once the
    sentence is said.
    """

    SERVER = "/talk_request_action"
    """
    The name the speech engine serves the action under.
    """

    INTERFACE = "tmc_voice_msgs/action/TalkRequest"
    """
    The action's interface, provided by the robot's ROS workspace.
    """


# %% saying a sentence


@dataclass(eq=False, repr=False, kw_only=True)
class TalkRequestTask(
    ActionServerTask[
        TalkRequest, TalkRequest.Goal, TalkRequest.Result, TalkRequest.Feedback
    ]
):
    """
    Sends :attr:`sentence` in English to :attr:`RobotVoiceAction.SERVER` and becomes
    true once the speech engine has said it.

    .. warning:: Setting the task up waits until a speech engine serves the action.
    """

    sentence: str
    """
    What the robot says, in English.
    """

    action_topic: str = field(default=RobotVoiceAction.SERVER, init=False)

    message_type: type[TalkRequest] = field(default=TalkRequest, init=False)

    def build_action_goal(self) -> None:
        self._action_goal = TalkRequest.Goal(
            data=Voice(language=Voice.ENGLISH, sentence=self.sentence)
        )

    def on_tick(self) -> ObservationStateValue:
        """
        :return: True once the speech engine has said :attr:`sentence`, else unknown.
        """
        if self._result is None:
            return ObservationStateValue.UNKNOWN
        return ObservationStateValue.TRUE


@dataclass(eq=False, repr=False, kw_only=True)
class SayAction(GoalAction):
    """
    Has the robot's speech engine say a sentence in English, and succeeds once the
    sentence is said, so the robot does nothing else while it speaks. A speech engine
    must run: on the robot, or :mod:`local_tts_node` in simulation.
    """

    sentence: str
    """
    What the robot says, in English.
    """

    def create_goal(self) -> StatechartNode:
        return TalkRequestTask(sentence=self.sentence)
