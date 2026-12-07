# Hand camera centring check on the real HSR

How to move the pre-grasp hand camera check from the MuJoCo simulation to the real
Toyota HSR. In simulation the check is done and tested. On the real robot, several
pieces still have to be built, and some facts about the robot have to be checked
first. Both are marked below.

## What the check does

Before every pickup, the robot reaches the pre-grasp pose. Right before the final
approach, it:

1. takes one image with the hand camera (`CaptureCameraFrameBeforeGrasp`),
2. gets the *mask* of the object in that image (its pixels) and checks that the middle
   of the mask lies in the centre region of the image (`CheckObjectCentredBeforeGrasp`,
   `ImageMask.is_centred`),
3. publishes the mask with the centre region drawn in on `/hand_camera/object_mask`
   (`ImageMaskPublisher`),
4. fails the pickup with `ObjectNotCentredInImage` if the object is not centred.

| Piece | Where | Works on the real robot? |
|---|---|---|
| `ImageMask`, `PixelRectangle`, `is_centred`, `to_image` | `semantic_digital_twin/datastructures/image_mask.py` | Yes, it only needs pixels |
| `ImageMaskPublisher` | `semantic_digital_twin/adapters/ros/image_mask_publisher.py` | Yes |
| `InsertionBeforeFinalApproach`, `CaptureCameraFrameBeforeGrasp`, `CheckObjectCentredBeforeGrasp` | `coraplex/robot_plans/plan_transformations.py` | Only after the change in step 4 |
| `MujocoSim.render_body_mask` (the mask) | `semantic_digital_twin/adapters/multi_sim.py` | **No**, simulation only |
| `RoboKudoSimulatedPerception` (the camera images) | `robokudo/io/simulated_camera.py` | **No**, simulation only. The real camera driver publishes the images |
| Demo wiring (`centring_camera_type`, `takes_camera_images`) | `demo_lab_cereal_to_shelf.py`, `demo_lab_cereal_and_chips_static.py` | **No**, it only switches the check on when a simulation runs |

## Step 1: Check the hand camera on the robot

None of this has been checked against the real robot yet. Do it before writing any code:

```bash
ros2 topic list | grep -i hand
ros2 topic info <hand camera image topic> -v
ros2 run rqt_image_view rqt_image_view
```

Write down:

- [ ] the topic of the hand camera's colour image, and whether it is `compressed`
- [ ] the topic of its `camera_info`
- [ ] the TF frame of the image (`header.frame_id`), and whether it matches the
      `hand_camera_frame` of the robot model
- [ ] the resolution, and how the image is turned. RoboKudo's `HsrHandCameraConfig` turns
      it 90° counter-clockwise (`rotate_image`). The simulation images are not turned.
- [ ] that the real hand camera has **no depth image**. The check doesn't need one.

> The topic names in `HandCameraName` (`/hand_camera/image_raw/compressed`, ...) were
> chosen for the simulation and are not confirmed for the real robot. RoboKudo's
> `config_hsr_handcam.py` points at the *head* camera topics, which looks like a
> copy-paste mistake. Fix both to match what the robot really publishes.

## Step 2: Build the RoboKudo ROS packages

The real mask comes from RoboKudo, and the coraplex tests also need `robokudo_msgs`.
In the ROS workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/workspace/src
vcs import < cram_ros2_packages/robokudo_ros/jazzy.repos   # robokudo_msgs, robokudo_test_data
cd ~/workspace
python3 -m colcon build --merge-install --packages-up-to robokudo_ros
source ~/workspace/install/setup.bash
```

Then run the coraplex tests, which can't run without `robokudo_msgs`:

```bash
python -m pytest test/coraplex_test/test_plan/test_plan_transformations.py
```

## Step 3: Get a mask from the real image

On the real robot nobody knows which pixel shows which body. The mask has to be found
in the image. Choose one of these, from quickest to most robust:

1. **Colour threshold.** It needs no RoboKudo, but has to be tuned for each object and
   for the lighting. Good for a first test with one well-coloured object.
2. **RoboKudo segmentation.** An analysis engine that segments the object, e.g. with the
   YOLO annotator (`ultralytics` is installed) or the existing SUTURO engines in
   `perception/robot/perception_m1_robokudo/`. It has to be configured for the hand
   camera topics from step 1.
3. **6D pose (FoundationPose).** It also returns the object's pose, so the same answer
   could later correct the grasp instead of only checking it.

Whatever is chosen, it has to produce an `ImageMask`: one `True` per pixel that shows
the object, in the orientation the centre region is drawn in.

## Step 4: Run the check where the plan runs

This is the main open problem.

`RealRobotPlanExecutor` turns the plan's statechart into JSON and sends it to Giskard,
which runs it. `CaptureCameraFrameBeforeGrasp` and `CheckObjectCentredBeforeGrasp`
insert `FunctionCall` steps, which call a Python function in *our* process. That
function can almost certainly not be sent to Giskard. **Check this first** with a
dry run (step 6). If it confirms the problem, the check has to become a statechart step
that Giskard can run.

The existing example is `RoboKudoQueryTask` in `coraplex/perception.py`. It holds only
data (the query), and asks RoboKudo over ROS when it is ticked. A centring check built
the same way would:

- [ ] be a statechart node that holds the object's name and the `centre_region_fraction`,
      not a Python function,
- [ ] ask RoboKudo (or a small ROS service you write) for the object's mask in the
      latest hand camera image,
- [ ] observe `TRUE` if the mask is centred and `FALSE` otherwise, so the reach fails as
      it does now,
- [ ] publish the mask with `ImageMaskPublisher` for watching.

`CheckObjectCentredBeforeGrasp` would then insert that node instead of a `FunctionCall`.
`InsertionBeforeFinalApproach` already finds the right place in the reach, and needs no
change.

The image step `CaptureCameraFrameBeforeGrasp` is not needed on the real robot. The
camera driver publishes images all the time, and the check reads the latest one.

## Step 5: Switch it on in the demo

`LabCerealShelvingDemonstration.build_context_extensions` only adds the check when a
simulation runs (`self.simulation is not None`), because the mask comes from it. For the
real robot:

- [ ] choose the mask source by run: `render_body_mask` in simulation, the real mask
      from step 3 on the robot
- [ ] leave `simulated_perception` empty on the robot. With it set, a run without
      physics fails with `PerceptionWithoutPhysicalSimulation`.
- [ ] run with `executor_type=RealRobotPlanExecutor`. Giskard has to be running on the
      robot, because the demo fetches its world from it (`fetch_real_world`).
- [ ] check the fixed poses of the static demo (`FixedPose` fields) against the real lab.
      They fit only the simulated scene and the default grasp.

## Step 6: Test in this order

1. **Robot standing still.** Hold the object in front of the hand camera and watch
   `/hand_camera/object_mask` in `rqt_image_view`. The white area should cover the
   object, and nothing else.
2. **Arm only.** Move the arm to the pre-grasp pose by hand or with a single reach, and
   check what the check decides. No grasp yet.
3. **Dry run of the plan with the check.** This also shows whether step 4 is needed.
4. **Full pickup,** first with the object exactly where the world model expects it,
   then moved by a few centimetres, so the check *has* to fail.

## Tuning

- **The centre region** is half the image by default (`centre_region_fraction=0.5`, a
  value picked without measurements). Choose it from step 6.2.
- **The object is cut off at the image edge.** The simulation images show that at the
  pre-grasp pose the object fills about a third of the image and runs off one side. In
  that direction, the middle of the visible part shifts with how much is cut off, so the
  check is weaker there. Options: check only the direction across the cut-off side, or
  look from a little further back.
- **The camera sits beside the gripper,** not in it. "Aligned" may not mean "in the
  image centre". Hold the gripper correctly aligned in front of the object once, and
  centre the region on where the object appears then.

## Next steps after the check works

- **Retry with another grasp** when the check fails (`TryInOrder`). The place and drop
  poses must then be computed from the grasp that actually worked, not from the first
  one.
- **Correct instead of failing:** use the mask's middle (or a RoboKudo pose) to correct
  the object's pose in the world before the final approach, as `DetectBeforeGrasp` does
  with the head camera.
