"""
Tests of how the HSR of the pick-and-place demonstration says its sentences, against a
mimic of the HSR's speech engine.

Run them from the repository's root, with the robot's ROS workspace sourced::

    pytest coraplex/demos/suturo_pick_and_place_challenge/demo_pick_and_place_m1_test.py

.. warning:: Run them in a ROS domain of their own: in the robot's domain, the HSR says
    the sentences of the tests as well.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from importlib.util import find_spec

import pytest
from coraplex.demonstrations import RobotDemonstrationRosSession
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.subscription import Subscription
from robokudo.annotators.detected_objects_announcer import RobotVoiceInput
from rosidl_runtime_py.utilities import get_action, get_message
from typing_extensions import Any, Iterator

from demo_pick_and_place_m1 import RobotVoice, RobotVoiceAction

pytestmark = pytest.mark.skipif(
    find_spec(RobotVoiceInput.MESSAGE.split("/")[0]) is None,
    reason="The messages of the HSR's speech engine are not installed",
)

# %% a speech engine that cuts sentences off


@dataclass(kw_only=True)
class InterruptingSpeechEngine:
    """
    Takes sentences on the topic and on the action of the HSR's speech engine and, as
    that engine does, cuts off the sentence it is saying when the next one arrives.
    """

    ros_node: Node
    """
    The node the engine takes the sentences on.
    """

    speaking_duration: float = 0.5
    """
    How long saying one sentence takes, in seconds.
    """

    said_sentences: list[str] = field(init=False, default_factory=list)
    """
    The sentences said to the end, in the order they were finished.
    """

    begun_sentence_count: int = field(init=False, default=0)
    """
    How many sentences the engine has begun to say.
    """

    lock: threading.Lock = field(init=False, default_factory=threading.Lock)
    """
    Keeps sentences that arrive at the same time from changing the counts at once.
    """

    subscription: Subscription = field(init=False)
    """
    The subscription the published sentences arrive through.
    """

    action_server: ActionServer = field(init=False)
    """
    The server of the action that says a sentence and finishes once it is said.
    """

    def __post_init__(self) -> None:
        callback_group = ReentrantCallbackGroup()
        self.subscription = self.ros_node.create_subscription(
            get_message(RobotVoiceInput.MESSAGE),
            RobotVoiceInput.TOPIC,
            self.say_published_sentence,
            10,
            callback_group=callback_group,
        )
        self.action_server = ActionServer(
            self.ros_node,
            get_action(RobotVoiceAction.INTERFACE),
            RobotVoiceAction.SERVER,
            execute_callback=self.say_requested_sentence,
            callback_group=callback_group,
        )

    def say(self, *, sentence: str) -> bool:
        """
        :param sentence: What the engine says.
        :return: Whether the sentence was said to the end, without another one arriving
            in the meantime.
        """
        with self.lock:
            self.begun_sentence_count += 1
            sentence_number = self.begun_sentence_count
        time.sleep(self.speaking_duration)
        with self.lock:
            if sentence_number != self.begun_sentence_count:
                return False
            self.said_sentences.append(sentence)
            return True

    def say_published_sentence(self, message: Any) -> None:
        """
        :param message: The sentence as it arrived on the topic.
        """
        self.say(sentence=message.sentence)

    def say_requested_sentence(self, goal_handle: ServerGoalHandle) -> Any:
        """
        :param goal_handle: The goal holding the sentence to say.
        :return: The empty result of the action, after the goal succeeded if the
            sentence was said to the end, else aborted.
        """
        if self.say(sentence=goal_handle.request.data.sentence):
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return get_action(RobotVoiceAction.INTERFACE).Result()


@pytest.fixture
def speech_engine() -> Iterator[InterruptingSpeechEngine]:
    with RobotDemonstrationRosSession.start("interrupting_speech_engine") as session:
        yield InterruptingSpeechEngine(ros_node=session.node)


@pytest.fixture
def robot_voice(speech_engine: InterruptingSpeechEngine) -> Iterator[RobotVoice]:
    with RobotDemonstrationRosSession.start("robot_voice") as session:
        yield RobotVoice(ros_node=session.node)


# %% saying sentences one after another


def test_each_sentence_is_said_to_the_end_before_the_next_one(
    speech_engine: InterruptingSpeechEngine, robot_voice: RobotVoice
) -> None:
    sentences = [
        "I see a cereal on the left and a chips on the right on the table.",
        "I will put the cereal on a shelf and throw the chips into the trash can.",
    ]

    for sentence in sentences:
        robot_voice.say(sentence=sentence)

    assert speech_engine.said_sentences == sentences
