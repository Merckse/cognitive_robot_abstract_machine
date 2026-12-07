"""
The action in which the robot says a sentence. Kept with the demos for now, until the
same action arrives in coraplex through another team's pull request.

.. note:: Importing this module needs ``tmc_voice_msgs`` from the robot's ROS
    workspace.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from tmc_voice_msgs.msg import Voice

from coraplex.robot_plans.actions.base import GoalAction
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.topics import PublishOnStart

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


# %% saying a sentence


@dataclass(eq=False, repr=False, kw_only=True)
class SayAction(GoalAction):
    """
    Hands a sentence to the robot's speech engine, which says it in English. Nothing is
    heard unless a speech engine runs: on the robot, or locally in simulation.

    The action succeeds once the sentence is handed over, so the robot speaks while the
    next action already runs.
    """

    sentence: str
    """
    What the robot says, in English.
    """

    def create_goal(self) -> StatechartNode:
        return PublishOnStart(
            topic_name=RobotVoiceTopic.SENTENCE_TO_SAY,
            msg=Voice(language=Voice.ENGLISH, sentence=self.sentence),
        )
