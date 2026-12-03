# Speech in simulation

`SayAction` (`say_action.py`) publishes each sentence on `/talk_request` as a
`tmc_voice_msgs/msg/Voice` message in English, the topic the HSR's own speech engine reads. It lives here for now, until
the same action arrives in coraplex through another team's pull request. The sentence is only heard if a text-to-speech
node is listening on that topic.

| Where the demo runs | What says the sentences |
|---|---|
| Real robot (Toya) | the robot's own speech engine |
| Simulation | `local_tts_node.py` from this folder, on your computer's speaker |

## Hearing the robot in simulation

Start the node in its own terminal, with the workspace's virtual environment active, and leave it
running while the demo runs:

```bash
source ~/cognitive_robot_abstract_machine/.venv/bin/activate
python ~/cognitive_robot_abstract_machine/coraplex/demos/suturo_pick_and_place_challenge/speech/local_tts_node.py
```

To try it out without a demo, publish a sentence from a second terminal:

```bash
ros2 topic pub --once /talk_request tmc_voice_msgs/msg/Voice "{language: 1, sentence: test}"
```

- It speaks English offline, one sentence at a time, in the order they arrive. Stop it with Ctrl+C.
- It needs a sourced ROS 2 installation, `tmc_voice_msgs` from the robot's workspace (`hsr_core`) and `spd-say`. If `which spd-say` prints nothing, install
  it with `sudo apt install speech-dispatcher`.
- If nothing is heard, check that `spd-say "hello"` is heard on its own and that
  `ros2 topic info /talk_request` shows a subscription.

## On the real robot

Do not run `local_tts_node.py` while the real robot is on the same ROS network. Your computer
would then say every sentence as well. Nothing has to be started on Toya: its speech engine
already listens on `/talk_request`.
