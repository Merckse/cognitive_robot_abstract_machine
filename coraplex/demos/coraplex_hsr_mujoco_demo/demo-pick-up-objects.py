"""
The HSR tries to pick up each object of the coraplex resources from the counter of
:mod:`demo`, to show which of them it can lift.

Each object is tried in a process of its own, so one that fails cannot affect the next;
the viewer opens for each object in turn. Run the whole survey from this folder::

    python demo-pick-up-objects.py

or try a single object by naming it::

    python demo-pick-up-objects.py BOWL

Add ``--headless`` to either to run without a viewer.
"""

from __future__ import annotations

import re
import subprocess
import sys
from copy import deepcopy
from dataclasses import dataclass, field

import numpy as np
from enum import Enum, StrEnum, auto
from pathlib import Path

from coraplex.plans.context_extensions import RobotAccess
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from krrood.exceptions import DataclassException
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bottle,
    Bowl,
    Bread,
    Cereal,
    Container,
    Cup,
    DishwasherTab,
    Knife,
    Milk,
    Spoon,
    Whisk,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.semantic_annotations import (
    SemanticAnnotationWithRootSpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import Scale
from typing_extensions import Self

from demo import MilkTransportDemonstration, SceneBody

# %% the objects


class ObjectMesh(PathEnumeration):
    """
    The meshes of the objects under the coraplex resources that are given in meters.

    ``apartment_bowl.stl`` is left out: it is given in millimeters, which an STL file
    cannot declare, so it would load a thousand times too large.
    """

    _ignore_ = ["folder"]
    folder = Path(__file__).resolve().parents[2] / "resources" / "objects"

    COKE_BOTTLE = folder / "Static_CokeBottle.stl"
    """
    A bottle of coke.
    """

    MILK_PITCHER = folder / "Static_MilkPitcher.stl"
    """
    A small jug for milk.
    """

    BIG_KNIFE = folder / "big-knife.stl"
    """
    A kitchen knife, lying flat.
    """

    BOWL = folder / "bowl.stl"
    """
    A bowl.
    """

    BREAD = folder / "bread.stl"
    """
    A loaf of bread.
    """

    BREAKFAST_CEREAL = folder / "breakfast_cereal.stl"
    """
    A box of breakfast cereal.
    """

    CUP = folder / "jeroen_cup.stl"
    """
    A cup.
    """

    MILK = folder / "milk.stl"
    """
    A milk carton.
    """

    SPOON = folder / "spoon.stl"
    """
    A spoon, lying flat.
    """

    WHISK = folder / "whisk.stl"
    """
    A whisk, lying flat.
    """

    DISHWASHER_TAB = folder / "dishwasher_tab.stl"
    """
    A dishwasher tab, a few centimetres across, lying flat.
    """


class MeshUpAxis(Enum):
    """
    The axis of a mesh file that points up when the object stands the way it is meant
    to.
    """

    Y = auto()
    """
    The convention of glTF and of the files converted from it.
    """

    Z = auto()
    """
    The convention of the world, so the mesh needs no turning.
    """

    def turn_upright(self) -> HomogeneousTransformationMatrix:
        """
        :return: The rotation that turns a mesh of this up axis to have the world's z
            axis pointing up.
        """
        match self:
            case MeshUpAxis.Y:
                return HomogeneousTransformationMatrix.from_xyz_rpy(roll=np.pi / 2)
            case MeshUpAxis.Z:
                return HomogeneousTransformationMatrix()


@dataclass(kw_only=True)
class PickUpObject:
    """
    An object the robot tries to pick up: its mesh, how the mesh stands and how large
    it is, and what the object is.
    """

    name: str
    """
    The name of the object, which its body and its semantic annotation take.
    """

    mesh_file: Path
    """
    The mesh file the object is shaped by, in meters.
    """

    semantic_annotation_type: type[IsGraspable]
    """
    What the object is, which decides the grasps it offers.
    """

    up_axis: MeshUpAxis = MeshUpAxis.Z
    """
    The axis of :attr:`mesh_file` that points up when the object stands.
    """

    scale: float = 1.0
    """
    The factor the mesh is scaled by in every direction.
    """

    @classmethod
    def from_object_mesh(
        cls, *, mesh: ObjectMesh, semantic_annotation_type: type[IsGraspable]
    ) -> Self:
        """
        :param mesh: A mesh of the coraplex resources.
        :param semantic_annotation_type: What the object is.
        :return: The object shaped by ``mesh`` and named after it.
        """
        return cls(
            name=mesh._name_,
            mesh_file=Path(mesh),
            semantic_annotation_type=semantic_annotation_type,
        )

    @classmethod
    def from_mesh_name(cls, mesh_name: str) -> Self:
        """
        :param mesh_name: The name of a member of :class:`ObjectMesh`.
        :return: The object of :class:`PickUpSurvey`'s default objects shaped by that
            mesh.
        """
        [pick_up_object] = [
            pick_up_object
            for pick_up_object in PickUpSurvey().objects
            if pick_up_object.name == mesh_name
        ]
        return pick_up_object

    def spawn(self, *, world: World) -> IsGraspable:
        """
        :param world: The world to put the object into, at its root.
        :return: The semantic annotation of the object, standing upright and free to be
            picked up.
        """
        graspable = SemanticAnnotationWithRootSpecification(
            name=self.name,
            semantic_annotation_type=self.semantic_annotation_type,
            root_specification=BodySpecification.mesh(
                self.name,
                str(self.mesh_file),
                scale=Scale(self.scale, self.scale, self.scale),
                origin=self.up_axis.turn_upright(),
                connection_specification=Connection6DoFSpecification(),
            ),
        ).spawn(world)
        ContactParameters.create_for_grasped_object().apply_to([graspable.root])
        return graspable


class CommandFlag(StrEnum):
    """
    The flags this script understands on its command line.
    """

    HEADLESS = "--headless"
    """
    Run the simulation without a viewer.
    """


# %% picking up one object


@dataclass
class ObjectNotLifted(DataclassException):
    """
    The plan finished, but the object does not hang above the counter.
    """

    mesh_name: str
    """
    The name of the object's mesh.
    """

    lowest_point_height: float
    """
    How high the object's lowest point is above the counter's top, in meters.
    """

    def error_message(self) -> str:
        return (
            f"The {self.mesh_name} was not lifted: its lowest point is "
            f"{self.lowest_point_height:.3f} m above the counter."
        )

    def suggest_correction(self) -> str:
        return "Watch the run with a viewer to see whether the grasp slips or misses."


@dataclass
class ObjectPickUpDemonstration(MilkTransportDemonstration):
    """
    The HSR takes an object from the counter in front of it and holds it up with its arm
    parked.
    """

    ros_node_name: str = "hsr_object_pick_up_demo"
    """
    Name of the node this demonstration registers.
    """

    pick_up_object: PickUpObject = field(
        default_factory=lambda: PickUpObject.from_object_mesh(
            mesh=ObjectMesh.MILK, semantic_annotation_type=Milk
        )
    )
    """
    The object the robot picks up.
    """

    fraction_of_height: float = 0.5
    """
    How far up the object's bounding box the hand takes hold of it, from 0 at its bottom
    to 1 at its top.
    """

    lift_height: float = 0.02
    """
    How far above :attr:`supporting_surface` the object's lowest point has to hang for it
    to count as lifted, in meters.
    """

    supporting_surface: str = SceneBody.COUNTER
    """
    The name of the body the object stands on before it is picked up.
    """

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(
            self.pick_up_object.name
        )

    def populate_scene(self, world: World) -> None:
        """
        Stand the object on the counter, free to be picked up.
        """
        graspable = self.pick_up_object.spawn(world=world)
        graspable.root.parent_connection.origin = self._milk_pose_on(
            world.get_body_by_name(SceneBody.COUNTER), graspable
        ).homogeneous_matrix

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Raise the torso, park the arm, take the object from the counter and park the arm
        again, holding the object up.
        """
        world = context.world
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        graspable = self.find_graspable(world=world)
        [arm] = hsrb.all_arms
        taking_pose = self._standing_pose_facing(
            self._milk_pose_on(world.get_body_by_name(SceneBody.COUNTER), graspable)
        )
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    ParkArmsAction(arms=hsrb.all_arms),
                    NavigateAction(planar_goal_pose=taking_pose),
                    PickUpAction(
                        grasp_candidate=self.find_grasp(graspable, taking_pose),
                        arm=arm,
                    ),
                    ParkArmsAction(arms=hsrb.all_arms),
                ]
            )
        )
        return statechart

    def find_grasp(
        self, graspable: IsGraspable, standing_pose: Pose2D
    ) -> GraspCandidate:
        """
        :param graspable: The object to take, standing upright.
        :param standing_pose: Where the robot stands while it takes the object.
        :return: The object's grasp closest to `standing_pose`, moved to
            :meth:`move_to_grasp_height`.
        """
        [closest] = GraspsByCloseness(
            graspable=graspable, standing_position=standing_pose, number_of_grasps=1
        )()
        return self.move_to_grasp_height(grasp=closest)

    def move_to_grasp_height(self, *, grasp: GraspCandidate) -> GraspCandidate:
        """
        :param grasp: A grasp of an upright object, given in the object's frame.
        :return: ``grasp`` moved up or down to :attr:`fraction_of_height` of the
            object's bounding box, keeping its position across the object and its
            orientation.
        """
        graspable = grasp.graspable
        box = graspable.root.collision.as_bounding_box_collection_in_frame(
            graspable.root
        ).bounding_box()
        grasp_pose = deepcopy(grasp.grasp_pose)
        grasp_pose.z = box.min_z + self.fraction_of_height * (box.max_z - box.min_z)
        return GraspCandidate(graspable=graspable, grasp_pose=grasp_pose)

    def find_graspable(self, *, world: World) -> IsGraspable:
        """
        :param world: The world the scene was populated in.
        :return: The semantic annotation of :attr:`pick_up_object`, found by the name of
            its mesh.
        """
        [graspable] = [
            annotation
            for annotation in world.get_semantic_annotations_by_type(
                self.pick_up_object.semantic_annotation_type
            )
            if annotation.root.name.name == self.pick_up_object.name
        ]
        return graspable

    def measure_lowest_point_height(self, *, world: World) -> float:
        """
        :param world: The world the plan ran in.
        :return: How high the object's lowest point is above the top of
            :attr:`supporting_surface`, in meters.
        """
        graspable = self.find_graspable(world=world)
        surface_top = (
            world.get_body_by_name(self.supporting_surface)
            .collision.as_bounding_box_collection_in_frame(world.root)
            .bounding_box()
            .max_z
        )
        lowest_point = (
            graspable.root.collision.as_bounding_box_collection_in_frame(world.root)
            .bounding_box()
            .min_z
        )
        return float(lowest_point - surface_top)

    def check_lifted(self, world: World) -> None:
        """
        :param world: The world the plan ran in.
        :raises ObjectNotLifted: If the object's lowest point hangs less than
            :attr:`lift_height` above :attr:`supporting_surface`.
        """
        lowest_point_height = self.measure_lowest_point_height(world=world)
        if lowest_point_height < self.lift_height:
            raise ObjectNotLifted(
                mesh_name=self.pick_up_object.name,
                lowest_point_height=lowest_point_height,
            )


# %% trying every object


@dataclass
class PickUpOutcome:
    """
    How the attempt to pick up one object ended.
    """

    pick_up_object: PickUpObject
    """
    The object the robot tried to pick up.
    """

    succeeded: bool
    """
    Whether the robot lifted the object off the counter.
    """

    error: str
    """
    The last exception the failed attempt reported, empty when it succeeded.
    """


@dataclass
class PickUpSurvey:
    """
    Tries to pick up each of :attr:`objects` in a process of its own and reports which of
    them the robot lifted.
    """

    objects: list[PickUpObject] = field(
        default_factory=lambda: [
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.COKE_BOTTLE, semantic_annotation_type=Bottle
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.MILK_PITCHER, semantic_annotation_type=Container
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.BIG_KNIFE, semantic_annotation_type=Knife
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.BOWL, semantic_annotation_type=Bowl
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.BREAD, semantic_annotation_type=Bread
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.BREAKFAST_CEREAL, semantic_annotation_type=Cereal
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.CUP, semantic_annotation_type=Cup
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.MILK, semantic_annotation_type=Milk
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.SPOON, semantic_annotation_type=Spoon
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.WHISK, semantic_annotation_type=Whisk
            ),
            PickUpObject.from_object_mesh(
                mesh=ObjectMesh.DISHWASHER_TAB, semantic_annotation_type=DishwasherTab
            ),
        ]
    )
    """
    The objects the robot tries to pick up, in order.
    """

    headless: bool = False
    """
    Whether each attempt runs without a viewer.
    """

    def attempt_command(self, *, pick_up_object: PickUpObject) -> list[str]:
        """
        :param pick_up_object: The object one attempt tries to pick up.
        :return: The command line that runs that attempt in a process of its own.
        """
        return [
            sys.executable,
            __file__,
            pick_up_object.name,
            *([CommandFlag.HEADLESS] if self.headless else []),
        ]

    def run(self) -> list[PickUpOutcome]:
        """
        :return: How the attempt to pick up each of :attr:`objects` ended, in order.
        """
        outcomes = []
        for pick_up_object in self.objects:
            print(f"Trying to pick up {pick_up_object.name} ...", flush=True)
            outcomes.append(self.try_object(pick_up_object=pick_up_object))
        return outcomes

    def try_object(self, *, pick_up_object: PickUpObject) -> PickUpOutcome:
        """
        :param pick_up_object: The object to pick up.
        :return: How the single attempt of :meth:`attempt_command` ended.
        """
        return self.run_attempt(
            pick_up_object=pick_up_object,
            command=self.attempt_command(pick_up_object=pick_up_object),
        )

    @staticmethod
    def run_attempt(
        *, pick_up_object: PickUpObject, command: list[str]
    ) -> PickUpOutcome:
        """
        :param pick_up_object: The object the attempt tries to pick up.
        :param command: The command line that runs the attempt in a process of its own.
        :return: How the attempt ended, with the last exception it reported if it failed.
        """
        attempt = subprocess.run(command, capture_output=True, text=True, check=False)
        if attempt.returncode == 0:
            return PickUpOutcome(pick_up_object, succeeded=True, error="")
        return PickUpOutcome(
            pick_up_object,
            succeeded=False,
            error=PickUpSurvey.last_reported_exception(error_output=attempt.stderr)
            or f"exit code {attempt.returncode}",
        )

    @staticmethod
    def last_reported_exception(*, error_output: str) -> str | None:
        """
        :param error_output: What a process wrote to its standard error.
        :return: The line naming the last exception it reported, or ``None`` if it
            reported none.
        """
        exception_lines = re.findall(
            r"^(?!Suggestion: )[A-Za-z_][\w.]*: .*$", error_output, flags=re.MULTILINE
        )
        return exception_lines[-1] if exception_lines else None

    @staticmethod
    def print_report(outcomes: list[PickUpOutcome]) -> None:
        """
        Print which objects the robot lifted and why the others failed.

        :param outcomes: How the attempts ended.
        """
        print("\nPick-up survey:")
        for outcome in outcomes:
            verdict = "lifted" if outcome.succeeded else "FAILED"
            print(f"  {outcome.pick_up_object.name:18s} {verdict:7s} {outcome.error}")


# %% running the demonstration


def pick_up(pick_up_object: PickUpObject, headless: bool = False) -> World:
    """
    Try to pick up a single object.

    :param pick_up_object: The object to pick up.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the object was picked up in.
    :raises ObjectNotLifted: If the robot did not lift the object.
    """
    demonstration = ObjectPickUpDemonstration(
        headless=headless, pick_up_object=pick_up_object
    )
    world = demonstration.run()
    demonstration.check_lifted(world)
    return world


def main() -> None:
    """
    Try every object, or the single object named on the command line.
    """
    arguments = sys.argv[1:]
    headless = CommandFlag.HEADLESS in arguments
    mesh_names = [
        argument for argument in arguments if argument != CommandFlag.HEADLESS
    ]
    if not mesh_names:
        PickUpSurvey.print_report(PickUpSurvey(headless=headless).run())
        return
    pick_up(PickUpObject.from_mesh_name(mesh_names[0]), headless=headless)


if __name__ == "__main__":
    main()
