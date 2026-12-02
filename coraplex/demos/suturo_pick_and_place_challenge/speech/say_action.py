"""
The action in which the robot says a sentence. Kept with the demos for now, until the
same action arrives in coraplex through another team's pull request.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from std_msgs.msg import String

from coraplex.robot_plans.actions.base import GoalAction
from cramph.node import StatechartNode
from giskardpy.motion_statechart.ros2_nodes.topics import PublishOnStart

# %% the robot's voice


class RobotVoiceTopic(StrEnum):
    """
    The topics of the text-to-speech node that gives the robot its voice.
    """

    SENTENCE_TO_SAY = "/tts_text"
    """
    Plain-text sentences, each of which the text-to-speech node says out loud on the
    speaker of the machine it runs on.
    """


# %% saying a sentence


@dataclass(eq=False, repr=False, kw_only=True)
class SayAction(GoalAction):
    """
    Hands a sentence to the text-to-speech node, which says it in English. Nothing is
    heard unless that node runs: on the robot, or locally in simulation.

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
            msg=String(data=self.sentence),
        )
