"""
The HSR tries to pick objects up from the counter of :mod:`demo` with its base starting
at many poses before each, in MuJoCo with collision avoidance, and reports how often and
why it fails as tables and figures.

Every trial runs in a process of its own, several at once. Run it from this folder::

    python demo-pick-up-survey.py                                   # every built-in object
    python demo-pick-up-survey.py MILK CUP --distances 0.45 0.6 --bearings -30 0 30
    python demo-pick-up-survey.py --mesh-folder ~/libs/STL --mesh-up-axis Y   # add a mesh folder
    python demo-pick-up-survey.py MILK --object-scales 0.6 1 1.4      # how large the object is
    python demo-pick-up-survey.py MILK --object-yaws 0 45 90          # how the object is turned
    python demo-pick-up-survey.py MILK --grasp-heights 0.3 0.5 0.7    # where up it is grasped
    python demo-pick-up-survey.py MILK --surface-heights 0.5 0.75 1   # how high the counter is
    python demo-pick-up-survey.py MILK --neighbor CUP --neighbor-gaps 0.02 0.1  # an object beside it
    python demo-pick-up-survey.py --report pick-up-survey-<time>      # redraw tables and figures

Every combination of the values given is one trial. The objects are named by the members
of :class:`ObjectMesh` of ``demo-pick-up-objects`` and by the file names, without their
suffix, of a mesh folder, whose semantic annotations ``stl_library_objects.csv`` names.
"""

from __future__ import annotations

import argparse
import csv
import importlib
import inspect
import itertools
import json
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from contextlib import ExitStack
from dataclasses import dataclass, field, replace
from datetime import datetime
from enum import Enum, IntEnum, StrEnum, auto
from pathlib import Path

import numpy as np
from coraplex.exceptions import MotionDidNotFinish
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
    PlanExecutor,
    PlanOutcome,
)
from coraplex.plans.failures import (
    MotionMadeNoProgress,
    MotionViolatedCollisionAvoidance,
    PlanFailure,
)
from coraplex.robot_plans.actions.base import Action
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from cramph.visualization import WorldVisualization
from krrood.adapters.json_serializer import from_json, to_json
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from coraplex.querying.grasp_closeness import GraspsByCloseness
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.reasoning.robot_predicates import robot_in_collision
from semantic_digital_twin.semantic_annotations import semantic_annotations
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Container
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale
from semantic_digital_twin.world_description.world_entity import Body

from demo import SceneBody
from pick_up_survey_report import SurveyReport
from pick_up_survey_trials import (
    GraspDirection,
    PickUpTrial,
    PlanarPoint,
    PlanarPose,
    Rectangle,
    StandingPose,
    SurveyResults,
    TrialMeasurements,
    TrialResult,
    TrialScene,
    TrialVerdict,
)

# The hyphen in the file name rules out an import statement.
pick_up_objects = importlib.import_module("demo-pick-up-objects")

# %% the objects to pick up


class CatalogueColumn(StrEnum):
    """
    The columns of a file naming the semantic annotation of each mesh of a folder.
    """

    FILE = "file"
    """
    The name of the mesh file, with its suffix.
    """

    SEMANTIC_ANNOTATION = "semantic_annotation"
    """
    The name of a class of :mod:`semantic_annotations` that offers grasps.
    """


class SurveyFile(StrEnum):
    """
    The files a survey reads and writes, by their names.
    """

    STL_LIBRARY_OBJECTS = "stl_library_objects.csv"
    """
    The semantic annotation of each mesh of the STL library, next to this script.
    """

    RESULTS = "results.json"
    """
    The results of every trial of a survey.
    """

    TRIALS = "trials"
    """
    The folder of the result file each trial's process writes.
    """

    LOGS = "logs"
    """
    The folder of what each trial's process printed.
    """


@dataclass(kw_only=True)
class ObjectCatalogue:
    """
    Every object a survey can pick up, by name: the built-in objects of
    ``demo-pick-up-objects`` and the meshes of a folder.
    """

    objects: dict[str, pick_up_objects.PickUpObject]
    """
    The objects, by their names.
    """

    @classmethod
    def from_mesh_folder(
        cls, *, folder: Path | None, up_axis: pick_up_objects.MeshUpAxis
    ) -> ObjectCatalogue:
        """
        :param folder: A folder of STL files in meters, or ``None`` for the built-in
            objects alone.
        :param up_axis: The axis that points up in the meshes of ``folder``.
        :return: The built-in objects and one object for every STL file of ``folder``,
            annotated as :attr:`SurveyFile.STL_LIBRARY_OBJECTS` names it, or as a
            :class:`Container` if it names no annotation for it.
        """
        objects = {
            built_in.name: built_in
            for built_in in pick_up_objects.PickUpSurvey().objects
        }
        if folder is None:
            return cls(objects=objects)
        annotation_types = cls.read_annotation_types()
        for mesh_file in sorted(folder.glob("*.stl"), key=lambda path: path.name):
            objects[mesh_file.stem] = pick_up_objects.PickUpObject(
                name=mesh_file.stem,
                mesh_file=mesh_file,
                semantic_annotation_type=annotation_types.get(
                    mesh_file.name, Container
                ),
                up_axis=up_axis,
            )
        return cls(objects=objects)

    @staticmethod
    def read_annotation_types() -> dict[str, type[IsGraspable]]:
        """
        :return: The semantic annotation :attr:`SurveyFile.STL_LIBRARY_OBJECTS` names
            for each mesh file, by the file's name.
        """
        graspable_types = {
            member.__name__: member
            for member in vars(semantic_annotations).values()
            if inspect.isclass(member) and issubclass(member, IsGraspable)
        }
        catalogue = Path(__file__).with_name(SurveyFile.STL_LIBRARY_OBJECTS)
        with catalogue.open() as rows:
            return {
                row[CatalogueColumn.FILE]: graspable_types[
                    row[CatalogueColumn.SEMANTIC_ANNOTATION]
                ]
                for row in csv.DictReader(rows)
            }


# %% picking an object up in one trial


@dataclass(kw_only=True)
class SilentVisualization(WorldVisualization):
    """
    Shows nothing, for a trial nobody watches, which saves publishing the world to RViz
    on every tick.
    """

    @property
    def is_rendering(self) -> bool:
        return False

    def _start(self, *, world: World, cleanup: ExitStack) -> None:
        pass


@dataclass(kw_only=True)
class DemonstrationOutcome:
    """
    How the run of a trial's demonstration ended.
    """

    world: World
    """
    The world the demonstration acted on.
    """

    plan_outcome: PlanOutcome
    """
    How the plan ended, holding why it failed instead of raising it.
    """


@dataclass(kw_only=True)
class TrialStart:
    """
    Where the things of a trial were before the plan began.
    """

    object_pose: np.ndarray
    """
    The object's frame in the world frame, as a homogeneous matrix.
    """

    neighbor_pose: np.ndarray | None
    """
    The neighbor's frame in the world frame, or ``None`` without a neighbor.
    """

    base_pose: PlanarPose
    """
    Where the robot's base stands.
    """


@dataclass(kw_only=True)
class PickUpTrialDemonstration(pick_up_objects.ObjectPickUpDemonstration):
    """
    The HSR, its base starting at :attr:`trial`'s standing pose before the object,
    raises its torso, parks its arm, takes the object from the counter and parks its
    arm again, holding the object up.
    """

    trial: PickUpTrial
    """
    The trial this demonstration performs, which sets everything but the objects.
    """

    neighbor: pick_up_objects.PickUpObject | None = None
    """
    The object standing next to :attr:`pick_up_object`, or ``None`` if it stands alone.
    """

    collision_avoidance: bool = True

    headless: bool = True

    simulated_world: World | None = field(init=False, default=None)
    """
    The world of :meth:`build_simulated_world`, built once.
    """

    plan_steps: list[Action] = field(init=False, default_factory=list)
    """
    The top-level steps of the plan, in order, once it is built.
    """

    grasp: GraspCandidate | None = field(init=False, default=None)
    """
    The grasp the plan takes, once it is built.
    """

    settled_object_pose: np.ndarray | None = field(init=False, default=None)
    """
    The object's frame in the world frame once the physics settled, ``None`` without
    physics.
    """

    @classmethod
    def from_trial(
        cls,
        *,
        trial: PickUpTrial,
        catalogue: ObjectCatalogue,
        settings: TrialSettings,
    ) -> PickUpTrialDemonstration:
        """
        :param trial: The trial to perform.
        :param catalogue: The objects the trial names.
        :param settings: How the trial is simulated.
        :return: The demonstration that performs ``trial``.
        """
        return cls(
            trial=trial,
            pick_up_object=replace(
                catalogue.objects[trial.object_name], scale=trial.object_scale
            ),
            neighbor=None
            if trial.neighbor_name is None
            else catalogue.objects[trial.neighbor_name],
            fraction_of_height=trial.grasp_height_fraction,
            ros_node_name=f"hsr_pick_up_survey_trial_{trial.index}",
            executor_type=settings.simulation.executor_type,
            headless=not settings.viewer,
            visualization=None if settings.viewer else SilentVisualization(),
            physics_step_size=settings.physics_step_size,
            no_slip_iterations=settings.no_slip_iterations,
        )

    # %% the scene

    def scene_specification(self) -> WorldSpecification:
        """
        The floor and the counter, its top at :attr:`PickUpTrial.surface_height` if the
        trial sets one.
        """
        if self.trial.surface_height is None:
            return WorldSpecification(objects=[self.floor, self.counter])
        [box] = self.counter.shapes
        position = self.counter.parent_T_self.to_np()[:3, 3]
        counter = BodySpecification.box(
            SceneBody.COUNTER,
            Scale(box.scale.x, box.scale.y, self.trial.surface_height),
            parent_T_self=HomogeneousTransformationMatrix.from_xyz_rpy(
                x=float(position[0]),
                y=float(position[1]),
                z=self.trial.surface_height / 2,
            ),
        )
        return WorldSpecification(objects=[self.floor, counter])

    def populate_scene(self, world: World) -> None:
        """
        Stand the object on the counter as :meth:`ObjectPickUpDemonstration.populate_scene`
        does, turned by :attr:`PickUpTrial.object_yaw_degrees`, and the neighbor beside
        it, :attr:`PickUpTrial.neighbor_gap` away on its left.
        """
        super().populate_scene(world)
        graspable = self.find_graspable(world=world)
        connection = graspable.root.parent_connection
        connection.origin = (
            connection.origin
            @ HomogeneousTransformationMatrix.from_xyz_rpy(
                yaw=np.radians(self.trial.object_yaw_degrees)
            )
        )
        if self.neighbor is None:
            return
        neighbor = self.neighbor.spawn(world=world)
        counter = world.get_body_by_name(SceneBody.COUNTER)
        sideways = (
            self.half_width_along_y(body=graspable.root)
            + self.half_width_along_y(body=neighbor.root)
            + self.trial.neighbor_gap
        )
        neighbor.root.parent_connection.origin = (
            HomogeneousTransformationMatrix.from_xyz_rpy(y=sideways)
            @ self._milk_pose_on(counter, neighbor).homogeneous_matrix
        )

    @staticmethod
    def half_width_along_y(*, body: Body) -> float:
        """
        :param body: A body standing in the world.
        :return: Half the extent of its bounding box along the world's y axis, in meters.
        """
        box = body.collision.as_bounding_box_collection_in_frame(
            body._world.root
        ).bounding_box()
        return float(box.max_y - box.min_y) / 2

    def build_simulated_world(self) -> World:
        """
        Differs from :meth:`RobotDemonstration.build_simulated_world` in building the
        world once, with the base at the trial's standing pose, the robot allowed to
        touch the floor and its hand allowed to touch the object.
        """
        if self.simulated_world is not None:
            return self.simulated_world
        world = super().build_simulated_world()
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        base_pose = self.compute_base_pose(world=world)
        robot.root.parent_connection.origin = (
            HomogeneousTransformationMatrix.from_xyz_rpy(
                x=base_pose.x, y=base_pose.y, yaw=base_pose.yaw
            )
        )
        [arm] = robot.all_arms
        mount = arm.end_effector.root.parent_connection.parent
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=[mount, *arm.end_effector.bodies_with_collision],
                    body_group_b=[self.find_graspable(world=world).root],
                )
            )
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[world.get_body_by_name(SceneBody.FLOOR)],
                )
            )
        self.simulated_world = world
        return world

    def compute_base_pose(self, *, world: World) -> PlanarPose:
        """
        :param world: The scene, with the object standing on the counter.
        :return: Where the trial's standing pose puts the base, measuring its bearing
            from the direction :meth:`_standing_pose_facing` stands the robot in.
        """
        object_position = self.find_graspable(
            world=world
        ).root.global_transform.to_np()[:3, 3]
        object_pose = Pose.from_xyz_rpy(
            x=float(object_position[0]),
            y=float(object_position[1]),
            z=float(object_position[2]),
            reference_frame=world.root,
        )
        default_standing = (
            self._standing_pose_facing(object_pose).homogeneous_matrix.to_np()[:3, 3]
        )
        outward = default_standing - object_position
        return self.trial.standing_pose.compute_base_pose(
            object_position=PlanarPoint.from_array(array=object_position),
            outward_direction=float(np.arctan2(outward[1], outward[0])),
        )

    def find_standing_collisions(self, *, world: World) -> list[str]:
        """
        :param world: The world of :meth:`build_simulated_world`, before the plan.
        :return: The pairs of bodies the robot touches or overlaps at its standing pose,
            apart from
            those :meth:`build_simulated_world` allows, each as ``body ↔ body``.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        contacts = robot_in_collision(robot)
        with world.modify_world():
            world.collision_manager.clear_temporary_rules()
        world.collision_manager.update_collision_matrix()
        return sorted(
            {
                self.name_pair(first=contact.body_a, second=contact.body_b)
                for contact in contacts
                if contact.distance <= 0.0
            }
        )

    @staticmethod
    def name_pair(*, first: Body, second: Body) -> str:
        """
        :return: The names of ``first`` and ``second`` in alphabetical order, joined so
            that the same two bodies always read the same.
        """
        return " ↔ ".join(sorted([str(first.name), str(second.name)]))

    # %% the plan

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Raise the torso, park the arm, take the object by its grasp closest to the base
        and park the arm again, holding the object up.
        """
        world = context.world
        robot = context.require_extension(extension_type=RobotAccess).robot
        graspable = self.find_graspable(world=world)
        [arm] = robot.all_arms
        base = PlanarPose.from_matrix(matrix=robot.root.global_transform.to_np())
        standing_pose = Pose2D.from_pose(
            Pose.from_xyz_rpy(x=base.x, y=base.y, yaw=base.yaw, reference_frame=world.root)
        )
        self.grasp = (
            self.find_top_grasp(graspable=graspable, standing_pose=standing_pose)
            if self.trial.grasp_direction is GraspDirection.TOP
            else self.find_grasp(graspable, standing_pose)
        )
        self.plan_steps = [
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            ParkArmsAction(arms=robot.all_arms),
            PickUpAction(grasp_candidate=self.grasp, arm=arm),
            ParkArmsAction(arms=robot.all_arms),
        ]
        statechart = Statechart(context=context)
        statechart.add_node(node=Sequence(nodes=self.plan_steps))
        return statechart

    def start_simulation(self, world: World) -> None:
        """
        Differs from :meth:`RobotDemonstration.start_simulation` in also recording
        where the object came to rest in :attr:`settled_object_pose`.
        """
        super().start_simulation(world)
        if self.simulation is None:
            return
        self.settled_object_pose = self.find_graspable(
            world=world
        ).root.global_transform.to_np()

    # %% the trial

    def perform_trial(self) -> TrialResult:
        """
        :return: How the trial ended: blocked, without running the plan, if the robot
            would stand inside the furniture, and judged by :meth:`judge` otherwise.
        """
        world = self.build_simulated_world()
        start = self.record_start(world=world)
        collisions = self.find_standing_collisions(world=world)
        if collisions:
            return TrialResult(
                trial=self.trial,
                verdict=TrialVerdict.STANDING_POSE_BLOCKED,
                failure_details=collisions,
                scene=self.describe_scene(world=world, start=start, ran=False),
            )
        return self.judge(outcome=self.attempt(), start=start)

    def attempt(self) -> DemonstrationOutcome:
        """
        Acquire a world and perform the plan against it once, like :meth:`run`, but
        return why the plan failed instead of raising it.
        """
        try:
            world = self.acquire_world()
            self.start_simulation(world)
            executor = self.create_executor(world)
            statechart = self.build_statechart(executor.context)
            executor.compile(statechart=statechart)
            plan_outcome = executor.attempt()
            executor.close()
        finally:
            self.tear_down()
        return DemonstrationOutcome(world=world, plan_outcome=plan_outcome)

    def find_top_grasp(
        self, *, graspable: IsGraspable, standing_pose: Pose2D
    ) -> GraspCandidate:
        """
        :param graspable: The object to take.
        :param standing_pose: Where the robot stands while it takes the object.
        :return: The grasp coming down onto the object at :attr:`fraction_of_height` of
            its bounding box, its fingers turned as the object's side grasp closest to
            ``standing_pose``.
        """
        [closest] = GraspsByCloseness(
            graspable=graspable, standing_position=standing_pose, number_of_grasps=1
        )()
        from_above = (
            closest.grasp_pose.homogeneous_matrix
            @ HomogeneousTransformationMatrix.from_xyz_rpy(pitch=np.pi / 2)
        )
        return self.move_to_grasp_height(
            grasp=GraspCandidate(
                graspable=graspable,
                grasp_pose=Pose(
                    orientation=from_above.pose.orientation,
                    reference_frame=graspable.root,
                ),
            )
        )

    def record_start(self, *, world: World) -> TrialStart:
        """
        :param world: The world of :meth:`build_simulated_world`, before the plan.
        :return: Where its things stand.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        return TrialStart(
            object_pose=self.find_graspable(world=world).root.global_transform.to_np(),
            neighbor_pose=None
            if self.neighbor is None
            else world.get_body_by_name(self.neighbor.name).global_transform.to_np(),
            base_pose=PlanarPose.from_matrix(
                matrix=robot.root.global_transform.to_np()
            ),
        )

    def judge(self, *, outcome: DemonstrationOutcome, start: TrialStart) -> TrialResult:
        """
        :param outcome: How the plan ended.
        :param start: Where the things of the trial stood before the plan.
        :return: The verdict, what the failure names and what the end looked like.
        """
        world = outcome.world
        failure = outcome.plan_outcome.failure
        measurements = self.measure(world=world, start=start)
        verdict, details = self.classify(failure=failure)
        if failure is None and measurements.lift_height < self.lift_height:
            verdict = TrialVerdict.NOT_LIFTED
        return TrialResult(
            trial=self.trial,
            verdict=verdict,
            failed_step=self.find_failed_step(),
            failure_details=details,
            message="" if failure is None else failure.error_message().strip(),
            measurements=measurements,
            scene=self.describe_scene(world=world, start=start, ran=True),
        )

    def classify(
        self, *, failure: PlanFailure | None
    ) -> tuple[TrialVerdict, list[str]]:
        """
        :param failure: Why the plan failed, ``None`` if it succeeded.
        :return: The verdict the failure stands for, and the body pairs, tasks or
            motions it names.
        """
        match failure:
            case None:
                return TrialVerdict.LIFTED, []
            case MotionViolatedCollisionAvoidance():
                return TrialVerdict.COLLISION_AVOIDANCE_VIOLATED, sorted(
                    {
                        self.name_pair(
                            first=violated.closest_points.body_a,
                            second=violated.closest_points.body_b,
                        )
                        for violated in failure.violation.violated_collisions
                    }
                )
            case MotionMadeNoProgress():
                return TrialVerdict.STALLED, sorted(
                    {
                        self.kind_of(node=task)
                        for task in failure.no_progress.stalled_tasks
                    }
                )
            case MotionDidNotFinish():
                return TrialVerdict.MOTION_UNFINISHED, sorted(
                    {self.kind_of(node=node) for node in failure.unfinished_motions}
                )
            case _:
                return TrialVerdict.PLAN_FAILED, [type(failure).__name__]

    @staticmethod
    def kind_of(*, node: StatechartNode) -> str:
        """
        :return: The unique name of ``node`` without the number that tells nodes of
            the same name apart, so the same task of different trials reads the same.
        """
        return node.unique_name.split("#")[0]

    def find_failed_step(self) -> str:
        """
        :return: The first step of the plan that did not succeed, followed by its
            unfinished actions from the outermost to the innermost; empty if every step
            succeeded.
        """
        for step in self.plan_steps:
            if step.life_cycle_state == LifeCycleValue.SUCCEEDED:
                continue
            unfinished = [
                node
                for node in step.descendants
                if isinstance(node, Action)
                and node.life_cycle_state
                not in [LifeCycleValue.SUCCEEDED, LifeCycleValue.NOT_STARTED]
            ]
            chain = [step, *sorted(unfinished, key=self.count_ancestors)]
            return " › ".join(type(node).__name__ for node in chain)
        return ""

    @staticmethod
    def count_ancestors(node: StatechartNode) -> int:
        """
        :return: How many nodes ``node`` is nested in.
        """
        count = 0
        while node.parent_node is not None:
            node = node.parent_node
            count += 1
        return count

    def measure(self, *, world: World, start: TrialStart) -> TrialMeasurements:
        """
        :param world: The world after the plan.
        :param start: Where the things of the trial stood before the plan.
        :return: What the end of the trial looked like.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        object_pose = self.find_graspable(world=world).root.global_transform.to_np()
        fingers_meet = (
            world.transform(arm.end_effector.tool_P_grasp_when_closed, world.root)
            .to_np()
            .flatten()[:3]
        )
        grasp_point = (object_pose @ self.grasp.grasp_pose.to_np())[:3, 3]
        base_end = PlanarPose.from_matrix(matrix=robot.root.global_transform.to_np())
        return TrialMeasurements(
            lift_height=self.measure_lowest_point_height(world=world),
            grasp_offset=float(np.linalg.norm(fingers_meet - grasp_point)),
            object_tilt_degrees=float(
                np.degrees(np.arccos(np.clip(object_pose[2, 2], -1.0, 1.0)))
            ),
            base_travel=base_end.distance_to(other=start.base_pose),
            neighbor_displacement=None
            if start.neighbor_pose is None
            else float(
                np.linalg.norm(
                    world.get_body_by_name(self.neighbor.name).global_transform.to_np()[
                        :2, 3
                    ]
                    - start.neighbor_pose[:2, 3]
                )
            ),
            settling_displacement=None
            if self.settled_object_pose is None
            else float(
                np.linalg.norm(
                    self.settled_object_pose[:3, 3] - start.object_pose[:3, 3]
                )
            ),
        )

    def describe_scene(
        self, *, world: World, start: TrialStart, ran: bool
    ) -> TrialScene:
        """
        :param world: The world of the trial, after the plan if it ran.
        :param start: Where the things of the trial stood before the plan.
        :param ran: Whether the plan ran, so the base has an end and a grasp was chosen.
        :return: Where the things of the trial were, for its figures.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        counter = world.get_body_by_name(SceneBody.COUNTER)
        surface = counter.collision.as_bounding_box_collection_in_frame(
            world.root
        ).bounding_box()
        base_box = robot.mobile_base.root.collision.as_bounding_box_collection_in_frame(
            robot.mobile_base.root
        ).bounding_box()
        grasp_frame = (
            None
            if self.grasp is None
            else start.object_pose @ self.grasp.grasp_pose.to_np()
        )
        return TrialScene(
            surface=Rectangle(
                min_x=float(surface.min_x),
                max_x=float(surface.max_x),
                min_y=float(surface.min_y),
                max_y=float(surface.max_y),
            ),
            object_outline=self.outline(
                body=self.find_graspable(world=world).root, pose=start.object_pose
            ),
            neighbor_outline=[]
            if self.neighbor is None
            else self.outline(
                body=world.get_body_by_name(self.neighbor.name),
                pose=start.neighbor_pose,
            ),
            base_start=start.base_pose,
            base_end=PlanarPose.from_matrix(matrix=robot.root.global_transform.to_np())
            if ran
            else None,
            base_radius=float(
                max(base_box.max_x - base_box.min_x, base_box.max_y - base_box.min_y)
                / 2
            ),
            grasp_point=None
            if grasp_frame is None
            else PlanarPoint.from_array(array=grasp_frame[:3, 3]),
            approach_direction=None
            if grasp_frame is None
            else PlanarPoint.from_array(
                array=grasp_frame[:3, 0] / max(np.linalg.norm(grasp_frame[:2, 0]), 1e-9)
            ),
        )

    @staticmethod
    def outline(*, body: Body, pose: np.ndarray) -> list[PlanarPoint]:
        """
        :param body: A body.
        :param pose: The body's frame in the world frame, as a homogeneous matrix.
        :return: The corners of the body's bounding box in its own frame, placed at
            ``pose`` in the world's xy plane, in order around it.
        """
        box = body.collision.as_bounding_box_collection_in_frame(body).bounding_box()
        corners = [
            (box.min_x, box.min_y),
            (box.max_x, box.min_y),
            (box.max_x, box.max_y),
            (box.min_x, box.max_y),
        ]
        return [
            PlanarPoint.from_array(
                array=pose @ np.array([float(x), float(y), 0.0, 1.0])
            )
            for x, y in corners
        ]


# %% running every trial


class Simulation(Enum):
    """
    How a trial's plan is simulated.
    """

    PHYSICS = auto()
    """
    In MuJoCo, where the object is held by friction alone.
    """

    KINEMATICS = auto()
    """
    Without physics, where the object hangs off the hand once grasped; much faster.
    """

    @property
    def executor_type(self) -> type[PlanExecutor]:
        """
        The executor that simulates a plan this way.
        """
        match self:
            case Simulation.PHYSICS:
                return PhysicallySimulatedPlanExecutor
            case Simulation.KINEMATICS:
                return KinematicallySimulatedPlanExecutor


@dataclass(kw_only=True)
class TrialSettings:
    """
    How every trial of a survey is simulated, the same for all of them.
    """

    simulation: Simulation = Simulation.PHYSICS
    """
    How the plans are simulated.
    """

    viewer: bool = False
    """
    Whether every trial opens a viewer of its physics.
    """

    physics_step_size: float = (
        pick_up_objects.ObjectPickUpDemonstration.physics_step_size
    )
    """
    The simulated time one step of the physics advances, in seconds.
    """

    no_slip_iterations: int = (
        pick_up_objects.ObjectPickUpDemonstration.no_slip_iterations
    )
    """
    Passes the physics spends removing the slip of soft contacts.
    """


class SurveyFlag(StrEnum):
    """
    The options of this script's command line.
    """

    DISTANCES = "--distances"
    BEARINGS = "--bearings"
    HEADINGS = "--headings"
    OBJECT_SCALES = "--object-scales"
    GRASP_HEIGHTS = "--grasp-heights"
    OBJECT_YAWS = "--object-yaws"
    SURFACE_HEIGHTS = "--surface-heights"
    NEIGHBOR = "--neighbor"
    NEIGHBOR_GAPS = "--neighbor-gaps"
    MESH_FOLDER = "--mesh-folder"
    MESH_UP_AXIS = "--mesh-up-axis"
    KINEMATIC = "--kinematic"
    VIEWER = "--viewer"
    PHYSICS_STEP_SIZE = "--physics-step-size"
    NO_SLIP_ITERATIONS = "--no-slip-iterations"
    WORKERS = "--workers"
    TRIAL_TIMEOUT = "--trial-timeout"
    OUTPUT = "--output"
    REPORT = "--report"
    TRIAL = "--trial"
    RESULT_FILE = "--result-file"
    GRASP_DIRECTIONS = "--grasp-directions"
    UNTIL_LIFTED = "--until-lifted"


class TimeoutCommand(StrEnum):
    """
    The program that stops a trial's process once it takes too long, and its options.
    """

    PROGRAM = "timeout"
    KILL_AFTER = "--kill-after=10"


class TimeoutExitCode(IntEnum):
    """
    The exit codes of :attr:`TimeoutCommand.PROGRAM` that say it stopped its command.
    """

    TERMINATED = 124
    KILLED = 137


@dataclass(kw_only=True)
class TrialLauncher:
    """
    Runs every trial in a process of its own, :attr:`workers` at once, and collects
    their results in :attr:`output_folder`.
    """

    output_folder: Path
    """
    Where the results, the logs and the report of the survey go.
    """

    settings: TrialSettings
    """
    How every trial is simulated.
    """

    mesh_arguments: list[str]
    """
    The command-line options that let a trial's process find the objects of a mesh
    folder.
    """

    workers: int = 4
    """
    How many trials run at once; each takes about a gigabyte of memory and two cores.
    """

    trial_timeout: float = 600.0
    """
    How long a trial's process may take before it is stopped, in seconds.
    """

    stops_at_first_lift: bool = False
    """
    Whether the trials not yet started are dropped once one lifts its object; the
    trials already running still finish.
    """

    def run(self, *, trials: list[PickUpTrial]) -> list[TrialResult]:
        """
        :param trials: The trials to run.
        :return: The result of each, in the order of ``trials``; the results so far are
            also saved after each trial ends.
        """
        for folder in [SurveyFile.TRIALS, SurveyFile.LOGS]:
            (self.output_folder / folder).mkdir(parents=True, exist_ok=True)
        results: dict[int, TrialResult] = {}
        began = time.monotonic()
        with ThreadPoolExecutor(max_workers=self.workers) as pool:
            running = [pool.submit(self.run_trial, trial=trial) for trial in trials]
            for finished in as_completed(running):
                result = finished.result()
                results[result.trial.index] = result
                self.report_progress(
                    result=result, done=len(results), total=len(trials), began=began
                )
                SurveyResults(
                    results=sorted(results.values(), key=self.trial_index)
                ).save(path=self.output_folder / SurveyFile.RESULTS)
                if self.stops_at_first_lift and result.verdict is TrialVerdict.LIFTED:
                    print(f"Lifted by {result.trial.label}", flush=True)
                    pool.shutdown(wait=True, cancel_futures=True)
        return sorted(results.values(), key=self.trial_index)

    @staticmethod
    def trial_index(result: TrialResult) -> int:
        """
        :return: The index of the trial ``result`` is the result of.
        """
        return result.trial.index

    def run_trial(self, *, trial: PickUpTrial) -> TrialResult:
        """
        :param trial: The trial to run in a process of its own.
        :return: The result its process wrote, or a crash or a timeout if it wrote none.
        """
        result_file = self.output_folder / SurveyFile.TRIALS / f"{trial.label}.json"
        log_file = self.output_folder / SurveyFile.LOGS / f"{trial.label}.log"
        began = time.monotonic()
        with log_file.open("w") as log:
            process = subprocess.run(
                self.trial_command(trial=trial, result_file=result_file),
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
        duration = time.monotonic() - began
        if result_file.exists():
            return replace(TrialResult.from_file(path=result_file), duration=duration)
        if process.returncode in list(TimeoutExitCode):
            return TrialResult(
                trial=trial, verdict=TrialVerdict.TIMED_OUT, duration=duration
            )
        return TrialResult(
            trial=trial,
            verdict=TrialVerdict.CRASHED,
            message=pick_up_objects.PickUpSurvey.last_reported_exception(
                error_output=log_file.read_text()
            )
            or f"exit code {process.returncode}",
            duration=duration,
        )

    def trial_command(self, *, trial: PickUpTrial, result_file: Path) -> list[str]:
        """
        :param trial: The trial to run.
        :param result_file: Where its process writes its result.
        :return: The command line that runs ``trial`` in a process of its own.
        """
        return [
            TimeoutCommand.PROGRAM,
            TimeoutCommand.KILL_AFTER,
            str(self.trial_timeout),
            sys.executable,
            __file__,
            SurveyFlag.TRIAL,
            json.dumps(to_json(trial)),
            SurveyFlag.RESULT_FILE,
            str(result_file),
            *self.mesh_arguments,
            *(
                [SurveyFlag.KINEMATIC]
                if self.settings.simulation is Simulation.KINEMATICS
                else []
            ),
            *([SurveyFlag.VIEWER] if self.settings.viewer else []),
            SurveyFlag.PHYSICS_STEP_SIZE,
            str(self.settings.physics_step_size),
            SurveyFlag.NO_SLIP_ITERATIONS,
            str(self.settings.no_slip_iterations),
        ]

    def report_progress(
        self, *, result: TrialResult, done: int, total: int, began: float
    ) -> None:
        """
        Print how a trial ended and how long the survey still needs.
        """
        elapsed = time.monotonic() - began
        remaining = elapsed / done * (total - done)
        print(
            f"[{done}/{total}] {result.trial.label}: {result.reason}"
            f" ({result.duration:.0f} s, about {remaining / 60:.0f} min left)",
            flush=True,
        )


# %% the trials of a survey


@dataclass(kw_only=True)
class SurveyGrid:
    """
    The values of every setting a survey tries; every combination of them is a trial.
    """

    distances: list[float] = field(default_factory=lambda: [0.45, 0.55, 0.65])
    """
    The distances of :class:`StandingPose`, in meters.
    """

    bearings_degrees: list[float] = field(
        default_factory=lambda: [-45.0, -30.0, -15.0, 0.0, 15.0, 30.0, 45.0]
    )
    """
    The bearings of :class:`StandingPose`, in degrees.
    """

    heading_offsets_degrees: list[float] = field(default_factory=lambda: [0.0])
    """
    The heading offsets of :class:`StandingPose`, in degrees.
    """

    object_scales: list[float] = field(default_factory=lambda: [1.0])
    """
    The factors the objects are scaled by.
    """

    grasp_height_fractions: list[float] = field(
        default_factory=lambda: [
            pick_up_objects.ObjectPickUpDemonstration.fraction_of_height
        ]
    )
    """
    How far up their bounding boxes the objects are grasped.
    """

    object_yaws_degrees: list[float] = field(default_factory=lambda: [0.0])
    """
    How far the objects are turned, in degrees.
    """

    surface_heights: list[float | None] = field(default_factory=lambda: [None])
    """
    The heights of the counter's top, ``None`` for the counter as it is built.
    """

    neighbor_name: str | None = None
    """
    The object standing next to every object, or ``None`` for none.
    """

    neighbor_gaps: list[float] = field(default_factory=lambda: [0.05])
    """
    The gaps between the objects and the neighbor, in meters.
    """

    grasp_directions: list[GraspDirection] = field(
        default_factory=lambda: [GraspDirection.SIDE]
    )
    """
    Where the hand comes from to take hold of the objects.
    """

    def create_trials(self, *, object_names: list[str]) -> list[PickUpTrial]:
        """
        :param object_names: The objects to pick up.
        :return: One trial for every combination of an object and the values of this
            grid, the neighbor gaps only counting with a neighbor.
        """
        combinations = itertools.product(
            object_names,
            self.object_scales,
            self.distances,
            self.bearings_degrees,
            self.heading_offsets_degrees,
            self.grasp_height_fractions,
            self.object_yaws_degrees,
            self.surface_heights,
            self.neighbor_gaps if self.neighbor_name is not None else [0.0],
            self.grasp_directions,
        )
        return [
            PickUpTrial(
                index=index,
                object_name=name,
                object_scale=scale,
                standing_pose=StandingPose(
                    distance=distance,
                    bearing_degrees=bearing,
                    heading_offset_degrees=heading,
                ),
                grasp_height_fraction=fraction,
                object_yaw_degrees=yaw,
                surface_height=height,
                neighbor_name=self.neighbor_name,
                neighbor_gap=gap,
                grasp_direction=direction,
            )
            for index, (
                name,
                scale,
                distance,
                bearing,
                heading,
                fraction,
                yaw,
                height,
                gap,
                direction,
            ) in enumerate(combinations)
            if name != self.neighbor_name
        ]


# %% the command line


def parse_command_line() -> argparse.Namespace:
    """
    :return: The objects and the options of this script's command line.
    """
    defaults = SurveyGrid()
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("objects", nargs="*", metavar="OBJECT", default=[])
    parser.add_argument(
        SurveyFlag.DISTANCES, nargs="+", type=float, default=defaults.distances
    )
    parser.add_argument(
        SurveyFlag.BEARINGS, nargs="+", type=float, default=defaults.bearings_degrees
    )
    parser.add_argument(
        SurveyFlag.HEADINGS,
        nargs="+",
        type=float,
        default=defaults.heading_offsets_degrees,
    )
    parser.add_argument(
        SurveyFlag.OBJECT_SCALES, nargs="+", type=float, default=defaults.object_scales
    )
    parser.add_argument(
        SurveyFlag.GRASP_HEIGHTS,
        nargs="+",
        type=float,
        default=defaults.grasp_height_fractions,
    )
    parser.add_argument(
        SurveyFlag.OBJECT_YAWS,
        nargs="+",
        type=float,
        default=defaults.object_yaws_degrees,
    )
    parser.add_argument(
        SurveyFlag.SURFACE_HEIGHTS,
        nargs="+",
        type=float,
        default=defaults.surface_heights,
    )
    parser.add_argument(SurveyFlag.NEIGHBOR)
    parser.add_argument(
        SurveyFlag.NEIGHBOR_GAPS, nargs="+", type=float, default=defaults.neighbor_gaps
    )
    parser.add_argument(
        SurveyFlag.GRASP_DIRECTIONS,
        nargs="+",
        type=GraspDirection,
        choices=list(GraspDirection),
        default=defaults.grasp_directions,
    )
    parser.add_argument(SurveyFlag.UNTIL_LIFTED, action="store_true")
    parser.add_argument(SurveyFlag.MESH_FOLDER, type=Path)
    parser.add_argument(
        SurveyFlag.MESH_UP_AXIS,
        choices=[axis._name_ for axis in pick_up_objects.MeshUpAxis],
        default=pick_up_objects.MeshUpAxis.Z._name_,
    )
    parser.add_argument(SurveyFlag.KINEMATIC, action="store_true")
    parser.add_argument(SurveyFlag.VIEWER, action="store_true")
    parser.add_argument(
        SurveyFlag.PHYSICS_STEP_SIZE,
        type=float,
        default=TrialSettings.physics_step_size,
    )
    parser.add_argument(
        SurveyFlag.NO_SLIP_ITERATIONS,
        type=int,
        default=TrialSettings.no_slip_iterations,
    )
    parser.add_argument(SurveyFlag.WORKERS, type=int, default=TrialLauncher.workers)
    parser.add_argument(
        SurveyFlag.TRIAL_TIMEOUT, type=float, default=TrialLauncher.trial_timeout
    )
    parser.add_argument(SurveyFlag.OUTPUT, type=Path)
    parser.add_argument(SurveyFlag.REPORT, type=Path)
    parser.add_argument(SurveyFlag.TRIAL)
    parser.add_argument(SurveyFlag.RESULT_FILE, type=Path)
    return parser.parse_args()


def main() -> None:
    """
    Redraw the report of :attr:`SurveyFlag.REPORT`, perform the single trial of
    :attr:`SurveyFlag.TRIAL`, or run a survey of every trial of the command line's grid
    and report it.
    """
    arguments = parse_command_line()
    if arguments.report is not None:
        results = SurveyResults.from_file(path=arguments.report / SurveyFile.RESULTS)
        SurveyReport(results=results.results).write(folder=arguments.report)
        return
    up_axis = pick_up_objects.MeshUpAxis[arguments.mesh_up_axis]
    catalogue = ObjectCatalogue.from_mesh_folder(
        folder=arguments.mesh_folder, up_axis=up_axis
    )
    settings = TrialSettings(
        simulation=Simulation.KINEMATICS if arguments.kinematic else Simulation.PHYSICS,
        viewer=arguments.viewer,
        physics_step_size=arguments.physics_step_size,
        no_slip_iterations=arguments.no_slip_iterations,
    )
    if arguments.trial is not None:
        trial = from_json(json.loads(arguments.trial))
        PickUpTrialDemonstration.from_trial(
            trial=trial, catalogue=catalogue, settings=settings
        ).perform_trial().save(path=arguments.result_file)
        return
    unknown = [
        name
        for name in [
            *arguments.objects,
            *([arguments.neighbor] if arguments.neighbor else []),
        ]
        if name not in catalogue.objects
    ]
    if unknown:
        sys.exit(f"Unknown objects {unknown}; known are {sorted(catalogue.objects)}")
    grid = SurveyGrid(
        distances=arguments.distances,
        bearings_degrees=arguments.bearings,
        heading_offsets_degrees=arguments.headings,
        object_scales=arguments.object_scales,
        grasp_height_fractions=arguments.grasp_heights,
        object_yaws_degrees=arguments.object_yaws,
        surface_heights=arguments.surface_heights,
        neighbor_name=arguments.neighbor,
        neighbor_gaps=arguments.neighbor_gaps,
        grasp_directions=arguments.grasp_directions,
    )
    trials = grid.create_trials(
        object_names=arguments.objects or list(catalogue.objects)
    )
    output_folder = arguments.output or Path(
        f"pick-up-survey-{datetime.now():%Y-%m-%dT%H-%M-%S}"
    )
    print(f"{len(trials)} trials, results in {output_folder}", flush=True)
    mesh_arguments = (
        []
        if arguments.mesh_folder is None
        else [
            SurveyFlag.MESH_FOLDER,
            str(arguments.mesh_folder.resolve()),
            SurveyFlag.MESH_UP_AXIS,
            up_axis._name_,
        ]
    )
    results = TrialLauncher(
        output_folder=output_folder,
        settings=settings,
        mesh_arguments=mesh_arguments,
        workers=arguments.workers,
        trial_timeout=arguments.trial_timeout,
        stops_at_first_lift=arguments.until_lifted,
    ).run(trials=trials)
    SurveyReport(results=results).write(folder=output_folder)


if __name__ == "__main__":
    main()
