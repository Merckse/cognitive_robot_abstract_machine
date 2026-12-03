"""
Says every sentence published on ``/talk_request`` out loud on this computer's speaker,
as the robot's own speech engine does on the robot, so that ``SayAction`` is heard in
simulation. Run it next to the demo; never on the robot.

    python coraplex/demos/suturo_pick_and_place_challenge/speech/local_tts_node.py
"""

from __future__ import annotations

import shutil
import subprocess
from dataclasses import dataclass, field
from enum import StrEnum

import rclpy
from krrood.exceptions import DataclassException
from rclpy.node import Node
from rclpy.subscription import Subscription
from tmc_voice_msgs.msg import Voice


# %% Topics
class VoiceTopic(StrEnum):
    """
    The ROS topics the speaker receives sentences on.
    """

    SENTENCE_TO_SAY = "/talk_request"
    """
    Sentences to say out loud, the same topic the robot's own speech engine reads.
    """


# %% Errors
@dataclass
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
@dataclass
class SpeechSynthesizer:
    """
    Says sentences in English on this computer's default speaker through
    speech-dispatcher, offline.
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

    def say(self, sentence: str) -> None:
        """
        Say the sentence and return once it has been said, so that sentences said one
        after another do not overlap.

        :param sentence: What is said.
        """
        subprocess.run(
            [self.program, "--wait", "--language", self.language, sentence],
            check=True,
        )


@dataclass
class SentenceSpeaker:
    """
    Says every sentence that arrives on :attr:`VoiceTopic.SENTENCE_TO_SAY`, in arrival
    order, and skips sentences without any words.
    """

    node: Node
    """
    The ROS node the subscription belongs to.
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
    The subscription the sentences arrive through.
    """

    def __post_init__(self) -> None:
        self.subscription = self.node.create_subscription(
            Voice,
            VoiceTopic.SENTENCE_TO_SAY,
            self.say_sentence,
            self.message_queue_depth,
        )

    def say_sentence(self, message: Voice) -> None:
        """
        :param message: The sentence to say, as it arrived on the topic. Its language is
            ignored: every sentence is said in :attr:`SpeechSynthesizer.language`.
        """
        sentence = message.sentence.strip()
        if not sentence:
            return
        self.node.get_logger().info(f"Saying: {sentence}")
        self.synthesizer.say(sentence)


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
        f"Saying every sentence on {VoiceTopic.SENTENCE_TO_SAY}."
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
