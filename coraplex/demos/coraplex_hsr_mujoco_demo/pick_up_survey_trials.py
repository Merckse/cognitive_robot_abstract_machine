"""
What one trial of the pick-up survey of ``demo-pick-up-survey`` sets up, and how it
ended.

A trial is one attempt of the robot to pick an object up from the counter, its base
starting at one :class:`StandingPose` before the object. These are plain records, so
the tables and figures of :mod:`pick_up_survey_report` can be redrawn from a results file
without the simulation.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import numpy as np
from krrood.adapters.json_serializer import from_json, to_json

# %% positions in the plane of the floor


@dataclass(kw_only=True)
class PlanarPoint:
    """
    A point, or a direction, in the world's xy plane.
    """

    x: float
    """
    The coordinate along the world's x axis, in meters.
    """

    y: float
    """
    The coordinate along the world's y axis, in meters.
    """

    @classmethod
    def from_array(cls, *, array: np.ndarray) -> PlanarPoint:
        """
        :param array: A vector whose first two entries are its x and y coordinates.
        :return: The point of those coordinates.
        """
        return cls(x=float(array[0]), y=float(array[1]))


@dataclass(kw_only=True)
class PlanarPose:
    """
    A position in the world's xy plane, and which way it faces about the world's z axis.
    """

    x: float
    """
    The coordinate along the world's x axis, in meters.
    """

    y: float
    """
    The coordinate along the world's y axis, in meters.
    """

    yaw: float
    """
    The direction faced, in radians counterclockwise from the world's x axis.
    """

    @classmethod
    def from_matrix(cls, *, matrix: np.ndarray) -> PlanarPose:
        """
        :param matrix: A homogeneous transformation in the world frame.
        :return: Its position and its heading in the world's xy plane.
        """
        return cls(
            x=float(matrix[0, 3]),
            y=float(matrix[1, 3]),
            yaw=float(np.arctan2(matrix[1, 0], matrix[0, 0])),
        )

    def distance_to(self, *, other: PlanarPose) -> float:
        """
        :param other: Another pose.
        :return: How far apart the positions of this pose and of ``other`` are, in
            meters.
        """
        return float(np.hypot(self.x - other.x, self.y - other.y))


@dataclass(kw_only=True)
class Rectangle:
    """
    An axis-aligned rectangle in the world's xy plane, such as the top of a surface.
    """

    min_x: float
    """
    The smallest x coordinate, in meters.
    """

    max_x: float
    """
    The largest x coordinate, in meters.
    """

    min_y: float
    """
    The smallest y coordinate, in meters.
    """

    max_y: float
    """
    The largest y coordinate, in meters.
    """


# %% what a trial sets up


@dataclass(kw_only=True)
class StandingPose:
    """
    Where the robot's base starts, relative to the object it picks up, in the plane of
    the floor.
    """

    distance: float
    """
    The horizontal distance from the object's origin to the base's origin, in meters.
    """

    bearing_degrees: float
    """
    The direction from the object to the base, in degrees counterclockwise from the
    direction pointing off the near edge of the surface.
    """

    heading_offset_degrees: float
    """
    How far the base is turned counterclockwise away from facing the object, in degrees.
    """

    def compute_base_pose(
        self, *, object_position: PlanarPoint, outward_direction: float
    ) -> PlanarPose:
        """
        :param object_position: The object's origin in the world's xy plane.
        :param outward_direction: The direction pointing off the near edge of the
            surface, in radians counterclockwise from the world's x axis.
        :return: The pose of the base's origin in the world's xy plane.
        """
        direction = outward_direction + np.radians(self.bearing_degrees)
        facing_the_object = direction + np.pi
        yaw = facing_the_object + np.radians(self.heading_offset_degrees)
        return PlanarPose(
            x=object_position.x + self.distance * float(np.cos(direction)),
            y=object_position.y + self.distance * float(np.sin(direction)),
            yaw=float(np.arctan2(np.sin(yaw), np.cos(yaw))),
        )


class GraspDirection(StrEnum):
    """
    Where the hand comes from to take hold of the object.
    """

    SIDE = "side"
    """
    From the side facing the robot, at the trial's grasp height.
    """

    TOP = "top"
    """
    Down onto the object's origin, the fingers turned as for the side grasp facing the
    robot.
    """


@dataclass(kw_only=True)
class PickUpTrial:
    """
    One attempt to pick an object up from the counter, with every setting the survey
    varies.
    """

    index: int
    """
    The position of this trial in its survey, which keeps the files of its trials apart.
    """

    object_name: str
    """
    The name of the member of ``ObjectMesh`` of ``demo-pick-up-objects`` to pick up.
    """

    object_scale: float
    """
    The factor the object's mesh is scaled by in every direction.
    """

    standing_pose: StandingPose
    """
    Where the robot's base starts, before the object.
    """

    grasp_height_fraction: float
    """
    How far up the object's bounding box the hand takes hold of it, from 0 at its bottom
    to 1 at its top.
    """

    object_yaw_degrees: float
    """
    How far the object is turned counterclockwise about its vertical axis from the way
    the counter usually stands it, in degrees.
    """

    surface_height: float | None
    """
    How high the counter's top stands above the floor, in meters; ``None`` keeps the
    counter as the demonstration builds it.
    """

    neighbor_name: str | None
    """
    The name of the member of ``ObjectMesh`` standing right next to the object, or
    ``None`` if it stands alone.
    """

    neighbor_gap: float
    """
    The free space between the footprints of the object and of its neighbor, in meters.
    """

    grasp_direction: GraspDirection = GraspDirection.SIDE
    """
    Where the hand comes from to take hold of the object.
    """

    @property
    def label(self) -> str:
        """
        A name for this trial that is unique within its survey and safe in a file name.
        """
        pose = self.standing_pose
        label = (
            f"{self.index:04d}-{self.object_name}-x{self.object_scale:.2f}"
            f"-d{pose.distance:.2f}"
            f"-b{pose.bearing_degrees:+.0f}-h{pose.heading_offset_degrees:+.0f}"
            f"-g{self.grasp_height_fraction:.2f}-y{self.object_yaw_degrees:+.0f}"
        )
        if self.surface_height is not None:
            label += f"-s{self.surface_height:.2f}"
        if self.neighbor_name is not None:
            label += f"-n{self.neighbor_name}{self.neighbor_gap:.2f}"
        if self.grasp_direction is not GraspDirection.SIDE:
            label += f"-{self.grasp_direction}"
        return label


# %% how a trial ended


class TrialVerdict(StrEnum):
    """
    How a trial ended, from the robot holding the object up to the trial never running.
    """

    LIFTED = "lifted"
    """
    The plan succeeded and the object hangs above the counter.
    """

    COLLISION_AVOIDANCE_VIOLATED = "collision avoidance violated"
    """
    A motion brought the robot closer to something than collision avoidance allows.
    """

    STALLED = "motion stalled"
    """
    A motion stopped approaching its goal, such as one the arm cannot reach.
    """

    NOT_LIFTED = "not lifted"
    """
    The plan succeeded, but the object does not hang above the counter: the grasp
    missed it or it slipped out.
    """

    MOTION_UNFINISHED = "motion unfinished"
    """
    The plan ended with a motion that did not succeed.
    """

    PLAN_FAILED = "plan failed"
    """
    The plan failed for a reason none of the other verdicts names.
    """

    CRASHED = "crashed"
    """
    The trial's process ended with an exception the plan did not report as its
    failure, such as running out of simulated time.
    """

    TIMED_OUT = "timed out"
    """
    The trial's process was stopped because it took longer than the survey allows.
    """

    STANDING_POSE_BLOCKED = "standing pose blocked"
    """
    The robot standing at the trial's pose would be inside the furniture, so the
    trial was not run.
    """

    @property
    def was_run(self) -> bool:
        """
        Whether the robot attempted the pick-up, so the trial counts towards a failure
        rate.
        """
        return self is not TrialVerdict.STANDING_POSE_BLOCKED


@dataclass(kw_only=True)
class TrialMeasurements:
    """
    What the end of a trial looked like, however the plan ended.
    """

    lift_height: float
    """
    How high the object's lowest point hangs above the counter's top, in meters.
    """

    grasp_offset: float
    """
    How far the point where the fingers meet is from the grasp point on the object, in
    meters; small while the object is held where it was meant to be.
    """

    object_tilt_degrees: float
    """
    How far the object's vertical axis leans away from the world's, in degrees.
    """

    base_travel: float
    """
    How far the base moved from where it started, in meters.
    """

    neighbor_displacement: float | None
    """
    How far the neighbor was pushed along the counter, in meters, or ``None`` without
    a neighbor.
    """

    settling_displacement: float | None
    """
    How far the object moved while the physics settled before the plan, in meters,
    such as an object that rolls; ``None`` without physics.
    """


@dataclass(kw_only=True)
class TrialScene:
    """
    Where the things of a trial were in the world's xy plane, for its figures.
    """

    surface: Rectangle
    """
    The top of the counter.
    """

    object_outline: list[PlanarPoint]
    """
    The corners of the object's bounding box at the start, in order around it.
    """

    neighbor_outline: list[PlanarPoint]
    """
    The corners of the neighbor's bounding box at the start, empty without a neighbor.
    """

    base_start: PlanarPose
    """
    Where the base started.
    """

    base_end: PlanarPose | None
    """
    Where the base ended, or ``None`` if the trial was not run.
    """

    base_radius: float
    """
    Half the larger side of the base's bounding box, in meters.
    """

    grasp_point: PlanarPoint | None
    """
    Where the hand was to take hold of the object at the start, or ``None`` if no grasp
    was chosen.
    """

    approach_direction: PlanarPoint | None
    """
    The unit direction the hand travels in towards :attr:`grasp_point`, or ``None`` if
    no grasp was chosen.
    """


@dataclass(kw_only=True)
class TrialResult:
    """
    How a trial ended, and what its end looked like.
    """

    trial: PickUpTrial
    """
    The trial this is the result of.
    """

    verdict: TrialVerdict
    """
    How the trial ended.
    """

    failed_step: str = ""
    """
    The actions that did not succeed, from the step of the plan down to the deepest
    one, empty if every step succeeded.
    """

    failure_details: list[str] = field(default_factory=list)
    """
    What the failure names: the body pairs that came too close, the tasks that stalled
    or the motions that did not finish.
    """

    message: str = ""
    """
    The message of the failure or of the exception that ended the trial.
    """

    measurements: TrialMeasurements | None = None
    """
    What the end of the trial looked like, ``None`` if the trial did not get to run.
    """

    scene: TrialScene | None = None
    """
    Where the things of the trial were, ``None`` if its process never built its world.
    """

    duration: float = 0.0
    """
    How long the trial's process took, in seconds of wall-clock time.
    """

    @property
    def reason(self) -> str:
        """
        The verdict, and the step of the plan it happened in if it names one, or the
        class of the exception a crash reported.
        """
        if self.verdict is TrialVerdict.CRASHED and ":" in self.message:
            return f"{self.verdict}: {self.message.split(':')[0].split('.')[-1]}"
        if not self.failed_step:
            return str(self.verdict)
        return f"{self.verdict} in {self.failed_step}"

    def save(self, *, path: Path) -> None:
        """
        :param path: The file to write this result to as JSON.
        """
        path.write_text(json.dumps(to_json(self)))

    @classmethod
    def from_file(cls, *, path: Path) -> TrialResult:
        """
        :param path: A file :meth:`save` wrote.
        :return: The result it holds.
        """
        return from_json(json.loads(path.read_text()))


@dataclass(kw_only=True)
class SurveyResults:
    """
    The results of every trial of a survey, in the order of the trials.
    """

    results: list[TrialResult]
    """
    The result of each trial.
    """

    def save(self, *, path: Path) -> None:
        """
        :param path: The file to write the results to as JSON.
        """
        path.write_text(json.dumps(to_json(self), indent=1))

    @classmethod
    def from_file(cls, *, path: Path) -> SurveyResults:
        """
        :param path: A file :meth:`save` wrote.
        :return: The results it holds.
        """
        return from_json(json.loads(path.read_text()))
