"""
What the raw demonstrations share: the kitchen with the HSR in it, how they run, in
MuJoCo, without physics or on the real HSR, whether they talk and perceive, how they
spawn and pick up objects and how they run their steps.
"""

# ruff: noqa: E402
from __future__ import annotations

# %% finding the modules of this folder and of the suturo challenge

import sys
from pathlib import Path

# Started from anywhere or imported by Giskard, the demos import each other and the
# shared modules of the suturo challenge, such as hsr_gripper, by their bare names.
sys.path[:0] = [
    folder
    for folder in map(
        str,
        [
            Path(__file__).resolve().parent,
            Path(__file__).resolve().parents[1] / "suturo_pick_and_place_challenge",
        ],
    )
    if folder not in sys.path
]

# %% imports

import argparse
import time
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

import mujoco
from typing_extensions import TYPE_CHECKING, Self

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
    PlanExecutor,
    SimulatedPlanExecutor,
)
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
    AllowCollisionRule,
)
from semantic_digital_twin.predefined_maps.kitchen_environment_new import (
    LocalizationMapKitchenEnvironment,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.contact import ContactParameters

if TYPE_CHECKING:
    from cramph.context import ContextExtension, StatechartContext
    from cramph.node import StatechartNode
    from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body

# %% the files shipped with the demonstrations


class DemoResourceFile(PathEnumeration):
    """
    The files in the ``ressources`` folder next to the demonstrations.
    """

    DISHWASHER_TAB = (
        Path(__file__).resolve().parent / "ressources" / "dishwasher_tab.stl"
    )
    """
    The mesh of the dishwasher tab.
    """


# %% how a demonstration runs


class ExecutionMode(StrEnum):
    """
    What performs the plan of a demonstration.
    """

    PHYSICS_SIMULATION = "mujoco"
    """
    The simulated HSR, with the physics of MuJoCo.
    """

    KINEMATIC_SIMULATION = "kinematic"
    """
    The simulated HSR without physics: MuJoCo is off.
    """

    REAL_ROBOT = "real"
    """
    The real HSR, driven through a running Giskard.
    """

    @property
    def executor_type(self) -> type[PlanExecutor]:
        """
        The executor that performs a plan this way.
        """
        if self is ExecutionMode.PHYSICS_SIMULATION:
            return PhysicallySimulatedPlanExecutor
        if self is ExecutionMode.KINEMATIC_SIMULATION:
            return KinematicallySimulatedPlanExecutor
        # Needs the robot's ROS workspace, which a simulated run does without.
        from hsr_gripper import HsrRealRobotPlanExecutor

        return HsrRealRobotPlanExecutor


@dataclass(kw_only=True)
class RunParameters:
    """
    How to run a raw demonstration.
    """

    execution: ExecutionMode = ExecutionMode.PHYSICS_SIMULATION
    """
    What performs the plan.
    """

    talking: bool = False
    """
    Whether the robot says what it is about to do.
    """

    perception: bool = False
    """
    Whether the robot looks for the object it takes.
    """

    headless: bool = False
    """
    Whether MuJoCo runs without a window.
    """

    collision_avoidance: bool = True
    """
    Whether the motions avoid collisions.
    """

    scene_joints_movable: bool = False
    """
    Whether the joints of the kitchen's furniture can move.
    """

    @classmethod
    def from_command_line(cls) -> Self:
        """
        :return: The parameters the command line of this process states.
        """
        parser = argparse.ArgumentParser()
        parser.add_argument(
            "--execution",
            type=ExecutionMode,
            choices=list(ExecutionMode),
            default=ExecutionMode.PHYSICS_SIMULATION,
        )
        parser.add_argument("--talking", action="store_true")
        parser.add_argument("--perception", action="store_true")
        parser.add_argument("--headless", action="store_true")
        parser.add_argument(
            "--no-collision-avoidance",
            dest="collision_avoidance",
            action="store_false",
        )
        parser.add_argument("--scene-joints-movable", action="store_true")
        return cls(**vars(parser.parse_args()))


# %% geometry


@dataclass(kw_only=True)
class SpotOnSurface:
    """
    A spot on the top of a horizontal surface where an object stands upright, in the
    frame of the surface's body.
    """

    x: float
    """
    Where the object stands along the x axis of the surface's body, in meters.
    """

    y: float
    """
    Where the object stands along the y axis of the surface's body, in meters.
    """

    yaw: float = 0.0
    """
    Which way the object faces, about the z axis of the surface's body.
    """

    def compute_resting_pose(self, *, surface: Body, body: Body) -> Pose:
        """
        :param surface: The body whose top the object stands on.
        :param body: The body of the object.
        :return: The pose of ``body`` in the frame of ``surface`` at which its lowest
            point rests on the top of ``surface``.
        """
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return Pose.from_xyz_rpy(
            x=self.x,
            y=self.y,
            z=surface_box.max_z - body_box.min_z,
            yaw=self.yaw,
            reference_frame=surface,
        )


# %% picking up


@dataclass(kw_only=True)
class AllowCollisionWithPickedObject(AllowCollisionRule):
    """
    Removes all collision checks that include the object being picked up, so the wrist
    may come close to an object deeper than the fingers reach into it.
    """

    graspable: IsGraspable
    """
    The object being picked up.
    """

    def _update(self, world: World) -> None:
        self.allowed_collision_bodies = {self.graspable.root}


@dataclass(eq=False, repr=False, kw_only=True)
class BaseHoldingPickUpAction(PickUpAction):
    """
    A :class:`PickUpAction` that lets the robot touch the object it picks up.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        return [
            *super().create_temporary_collision_rules(),
            AllowCollisionWithPickedObject(graspable=self.grasp_candidate.graspable),
        ]


# %% the demonstration


@dataclass(kw_only=True)
class RawDemonstration(RobotDemonstration):
    """
    A demonstration of the HSR in the kitchen of the localization map, simulated or on
    the real robot.
    """

    used_robot: type[AbstractRobot] = HSRB
    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    collision_avoidance: bool = True
    scene_joints_movable: bool = False

    talking: bool = False
    """
    Whether the robot says what it is about to do.
    """

    perception: bool = False
    """
    Whether the robot looks for the object it takes.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=HomogeneousTransformationMatrix
    )
    """
    Where the simulated HSR stands before the plan begins; the real robot starts where
    it stands.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters.
    """

    friction_cone: mujoco.mjtCone = mujoco.mjtCone.mjCONE_ELLIPTIC
    """
    The friction cone of the contacts, the elliptic one keeping a held object from
    creeping.
    """

    impedance_ratio: float = 2.0
    """
    How much harder sliding is than pressing in.
    """

    keep_viewer_open: bool = True
    """
    Whether the MuJoCo window stays open, with the physics running, until it is closed
    by hand.
    """

    viewer_refresh_period: timedelta = timedelta(milliseconds=20)
    """
    How much the physics advances between two refreshes of a window left open.
    """

    @classmethod
    def from_parameters(cls, *, parameters: RunParameters) -> Self:
        """
        :param parameters: How the demonstration runs.
        :return: The demonstration running that way.
        """
        return cls(
            executor_type=parameters.execution.executor_type,
            talking=parameters.talking,
            perception=parameters.perception,
            headless=parameters.headless,
            collision_avoidance=parameters.collision_avoidance,
            scene_joints_movable=parameters.scene_joints_movable,
        )

    @property
    def runs_in_simulation(self) -> bool:
        """
        Whether the plan is performed in a simulation rather than by the real robot.
        """
        return issubclass(self.executor_type, SimulatedPlanExecutor)

    # %% the scene and its physics

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=LocalizationMapKitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        self.allow_touching(
            world=world,
            bodies=[
                floor.root for floor in world.get_semantic_annotations_by_type(Floor)
            ],
        )
        return world

    def build_simulation(self, world: World) -> MujocoSim:
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=self.friction_cone,
            impratio=self.impedance_ratio,
        )

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        return [RobotAccess(robot=robot)]

    def tear_down(self) -> None:
        """
        Waits for the window to be closed if :attr:`keep_viewer_open`, then does what
        :meth:`RobotDemonstration.tear_down` does.
        """
        if self.keep_viewer_open and self.simulation is not None and not self.headless:
            while self.simulation.simulator.renderer.is_running():
                self.simulation.step_simulation(self.viewer_refresh_period)
                time.sleep(self.viewer_refresh_period.total_seconds())
        super().tear_down()

    # %% objects

    def allow_touching(self, *, world: World, bodies: list[Body]) -> None:
        """
        :param world: The world the plan is performed in.
        :param bodies: What collision avoidance then ignores for the whole robot.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision, body_group_b=bodies
                )
            )

    def spawn_graspable(
        self,
        *,
        world: World,
        annotation_type: type[IsGraspable],
        name: str,
        mesh_file: Path,
    ) -> IsGraspable:
        """
        :return: The object, spawned from its mesh, free to move and with the contacts a
            gripper holds it by.
        """
        graspable = annotation_type.get_annotation_specification(
            name=name,
            root_specification=BodySpecification.mesh(
                name,
                str(mesh_file),
                connection_specification=Connection6DoFSpecification(),
            ),
        ).spawn(world)
        ContactParameters.create_for_grasped_object().apply_to(
            graspable.bodies_with_collision
        )
        return graspable

    # %% the plan

    def create_saying_steps(self, *, sentence: str) -> list[StatechartNode]:
        """
        :param sentence: What the robot says, in English.
        :return: The steps saying ``sentence``, none if :attr:`talking` is off.
        """
        if not self.talking:
            return []
        # Needs tmc_voice_msgs, which a silent run does without.
        from speech.say_action import SayAction

        return [SayAction(sentence=sentence)]

    def execute_steps(self, *, world: World, steps: list[StatechartNode]) -> None:
        """
        Run ``steps`` one after the other as one statechart against ``world``.

        :param world: The world the plan is performed in.
        :param steps: The steps to run.
        """
        self.execute_statechart(
            world,
            lambda context: self.build_sequence_statechart(
                context=context, steps=steps
            ),
        )

    @staticmethod
    def build_sequence_statechart(
        *, context: StatechartContext, steps: list[StatechartNode]
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param steps: The steps of the statechart.
        :return: A statechart running ``steps`` one after the other.
        """
        statechart = Statechart(context=context)
        statechart.add_node(node=Sequence(nodes=steps))
        return statechart
