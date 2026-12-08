# Speech

`SayAction` (`say_action.py`) sends each sentence in English as a goal of the `/talk_request_action` action
(`tmc_voice_msgs/action/TalkRequest`) of the HSR's speech engine, and succeeds only once the sentence has been said: the
robot does nothing else while it speaks. It lives here for now, until the same action arrives in coraplex through
another team's pull request.

| Where the demo runs | What says the sentences |
|---|---|
| Real robot (Toya) | the robot's own speech engine |
| Simulation | `local_tts_node.py` from this folder, on your computer's speaker |

> **Warning:** a plan with a `SayAction` waits, before it starts, until a speech engine serves `/talk_request_action`.
> In simulation, start `local_tts_node.py` first, or the demo waits forever at
> `Waiting for action server /talk_request_action`.

## Hearing the robot in simulation

> **Warning:** on the laptop of the robot, `ROS_DOMAIN_ID=5` puts every node into Toya's ROS network, so Toya says the
> sentences of a simulated run too. For simulation only, run `export ROS_DOMAIN_ID=87` (any number but 5) in *both*
> terminals first.

Start the node in its own terminal, from the demo folder, with the workspace's virtual environment active, and leave it
running while the demo runs:

```bash
source ~/libs/cram-suturo/cognitive_robot_abstract_machine/.venv/bin/activate
cd ~/libs/cram-suturo/cognitive_robot_abstract_machine/coraplex/demos/suturo_pick_and_place_challenge
python -m speech.local_tts_node
```

To try it out without a demo, send a sentence from a second terminal:

```bash
ros2 action send_goal /talk_request_action tmc_voice_msgs/action/TalkRequest "{data: {language: 1, sentence: test}}"
```

- It speaks English offline, one sentence at a time, in the order they arrive. Stop it with Ctrl+C.
- It also says every sentence published on `/talk_request`.
- It needs a sourced ROS 2 installation, `tmc_voice_msgs` from the robot's workspace (`hsr_core`) and `spd-say`. If
  `which spd-say` prints nothing, install it with `sudo apt install speech-dispatcher`.
- If nothing is heard, check that `spd-say "hello"` is heard on its own and that
  `ros2 action info /talk_request_action` shows a server.

## On the real robot

Do not run `local_tts_node.py` while the real robot is on the same ROS network. Your computer would then say every
sentence as well, and two servers would answer `/talk_request_action`. Nothing has to be started on Toya: its speech
engine already serves `/talk_request_action`.
