"""
Says every sentence sent to the robot's speech engine out loud on this computer's
speaker, as the engine does on the robot, so that :class:`SayAction` is heard in
simulation. Run it next to the demo, from the demo folder; never on the robot::

    python -m speech.local_tts_node
"""

from __future__ import annotations

import shutil
import subprocess
from dataclasses import dataclass, field

import rclpy
from krrood.exceptions import DataclassException
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node
from rclpy.subscription import Subscription
from tmc_voice_msgs.action import TalkRequest
from tmc_voice_msgs.msg import Voice

from speech.say_action import RobotVoiceAction, RobotVoiceTopic


# %% Errors
@dataclass(kw_only=True)
class SpeechSynthesizerMissing(DataclassException):
    """
    Raised when the program that would say sentences out loud is not installed.
    """

    program: str
    """
    The command line program that was looked for.
    """

    def error_message(self) -> str:
        return f"The speech synthesizer {self.program!r} is not installed."

    def suggest_correction(self) -> str:
        return "Install speech-dispatcher, which provides it: sudo apt install speech-dispatcher"


# %% Speaking
@dataclass(kw_only=True)
class SpeechSynthesizer:
    """
    Says sentences in English on this computer's default speaker through speech-
    dispatcher, offline.
    """

    program: str = "spd-say"
    """
    The command line program of speech-dispatcher that says a sentence.
    """

    language: str = "en"
    """
    Language code of the voice the sentences are said in.
    """

    def __post_init__(self) -> None:
        if shutil.which(self.program) is None:
            raise SpeechSynthesizerMissing(program=self.program)

    def say(self, *, sentence: str) -> None:
        """
        Say the sentence and return once it has been said, so that sentences said one
        after another do not overlap.

        :param sentence: What is said.
        """
        subprocess.run(
            [self.program, "--wait", "--language", self.language, sentence],
            check=True,
        )


@dataclass(kw_only=True)
class SentenceSpeaker:
    """
    Says every sentence that arrives on :attr:`RobotVoiceTopic.SENTENCE_TO_SAY` or as a
    goal of :attr:`RobotVoiceAction.SERVER`, in arrival order, and skips sentences
    without any words.

    A goal succeeds once its sentence is said.
    """

    node: Node
    """
    The ROS node the subscription and the action server belong to.
    """

    synthesizer: SpeechSynthesizer
    """
    Says the sentences out loud.
    """

    message_queue_depth: int = 10
    """
    Number of sentences kept while an earlier sentence is still being said.
    """

    subscription: Subscription = field(init=False)
    """
    The subscription the topic's sentences arrive through.
    """

    talk_request_server: ActionServer = field(init=False)
    """
    The action server the action's sentences arrive through.
    """

    def __post_init__(self) -> None:
        self.subscription = self.node.create_subscription(
            Voice,
            RobotVoiceTopic.SENTENCE_TO_SAY,
            self.say_sentence,
            self.message_queue_depth,
        )
        self.talk_request_server = ActionServer(
            self.node, TalkRequest, RobotVoiceAction.SERVER, self.say_requested_sentence
        )

    def say_sentence(self, message: Voice) -> None:
        """
        :param message: The sentence to say, as it arrived. Its language is ignored:
            every sentence is said in :attr:`SpeechSynthesizer.language`.
        """
        sentence = message.sentence.strip()
        if not sentence:
            return
        self.node.get_logger().info(f"Saying: {sentence}")
        self.synthesizer.say(sentence=sentence)

    def say_requested_sentence(
        self, goal_handle: ServerGoalHandle
    ) -> TalkRequest.Result:
        """
        Say the goal's sentence as :meth:`say_sentence` does and succeed the goal.

        :param goal_handle: The accepted goal, holding the sentence.
        :return: The empty result of a sentence that has been said.
        """
        self.say_sentence(goal_handle.request.data)
        goal_handle.succeed()
        return TalkRequest.Result()


# %% Running


def main() -> None:
    """
    Say every sentence that arrives until stopped with Ctrl+C.
    """
    rclpy.init()
    speaker = SentenceSpeaker(
        node=rclpy.create_node("local_tts_node"), synthesizer=SpeechSynthesizer()
    )
    speaker.node.get_logger().info(
        f"Saying every sentence on {RobotVoiceTopic.SENTENCE_TO_SAY} and "
        f"{RobotVoiceAction.SERVER}."
    )
    try:
        rclpy.spin(speaker.node)
    except KeyboardInterrupt:
        pass
    finally:
        speaker.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
