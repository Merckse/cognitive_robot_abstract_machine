"""
The HSR picks up an object from the dining table, drives in front of the cupboard and
sets it down at a fixed spot on its second shelf layer from the bottom.

Run it from this folder, in MuJoCo, without physics or on the real HSR::

    python demo_pick_and_place_shelf_better-raw.py --execution mujoco
    python demo_pick_and_place_shelf_better-raw.py --execution kinematic
    python demo_pick_and_place_shelf_better-raw.py --execution real --talking --perception

Perception looks at the world model in simulation and asks RoboKudo on the real HSR;
without it, the cereal is assumed to stand at its spot on the dining table.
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

import importlib
import re
import time
from collections import Counter
from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np
from typing_extensions import TYPE_CHECKING

from coraplex.perception import PerceptionQuery, RoboKudoQuerying
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import LookAtAction, NavigateAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Parallel, Sequence
from giskardpy.motion_statechart.tasks.collision_avoidance import (
    UpdateTemporaryCollisionRules,
)
from krrood.patterns.path_enumeration import PathEnumeration
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DiningTable,
    ShelfLayer,
    TrashCan,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import (
    Scale,
    VolumetricBoundingBox,
)

from demo_initialize import (
    BaseHoldingPickUpAction,
    ExecutionMode,
    RawDemonstration,
    RunParameters,
    SpotOnSurface,
)
from perception.robot.shelf_ontology import BreakfastCereal, DetectedObjectCategory

if TYPE_CHECKING:
    from numpy.typing import NDArray
    from robokudo_msgs.msg import ObjectDesignator

    from cramph.context import StatechartContext
    from cramph.node import StatechartNode
    from cramph.statechart import Statechart
    from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
    from semantic_digital_twin.robots.robot_parts import Arm
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world import World

# %% names


class SceneFile(PathEnumeration):
    """
    The meshes of the objects the demonstration adds to the kitchen.
    """

    CEREAL = (
        Path(__file__).resolve().parents[2]
        / "resources"
        / "objects"
        / "breakfast_cereal.stl"
    )


class SceneBody(StrEnum):
    """
    The names of the bodies and annotations the demonstration relies on.
    """

    CUPBOARD = "cupboard"
    """
    The open cupboard with shelf layers beside the dining table.
    """

    CEREAL = "cereal"
    """
    The cereal box on the dining table, taken when the robot does not perceive.
    """


class Announcement(StrEnum):
    """
    What the HSR says, with ``{object_name}`` filled in with the spoken name of the
    object it handles.
    """

    NOTHING_PERCEIVED = "I didn't perceive anything."
    PICKING_UP = "I will pick up the {object_name}."
    PUTTING_IN_SHELF = "I will put the {object_name} in the shelf."


# %% geometry


@dataclass(kw_only=True)
class LayerFront:
    """
    The front edge of a shelf layer, on the side the cabinet's opening exposes.

    The layer's supporting surface has to be calculated beforehand.
    """

    layer: ShelfLayer
    """
    The layer things are put on.
    """

    opening_direction: NDArray[np.float64]
    """
    The horizontal unit vector from the cabinet out of its opening, in the frame of the
    layer's supporting surface.
    """

    @property
    def inward_direction(self) -> NDArray[np.float64]:
        """
        The horizontal unit vector from the opening into the cabinet.
        """
        return -self.opening_direction

    @property
    def inward_yaw(self) -> float:
        """
        The yaw of :attr:`inward_direction` in the frame of the supporting surface.
        """
        inward_x, inward_y = self.inward_direction
        return float(np.arctan2(inward_y, inward_x))

    @property
    def middle(self) -> NDArray[np.float64]:
        """
        The middle of the front edge.
        """
        surface = self.layer.supporting_surface
        box = surface.area.as_bounding_box_collection_in_frame(surface).bounding_box()
        center = np.array([(box.min_x + box.max_x) / 2, (box.min_y + box.max_y) / 2])
        half_size = np.array([box.max_x - box.min_x, box.max_y - box.min_y]) / 2
        half_depth = float(np.abs(self.inward_direction) @ half_size)
        return center - half_depth * self.inward_direction

    def compute_standing_pose(self, *, distance: float) -> Pose2D:
        """
        :param distance: How far the robot's base stands before the front edge, in
            meters.
        :return: Where the robot's base stands, ``distance`` before the middle of the
            front edge and facing into the cabinet, in the world frame.
        """
        surface = self.layer.supporting_surface
        world = surface._world
        x, y = self.middle - distance * self.inward_direction
        return Pose2D.from_pose(
            world.transform(
                Pose.from_xyz_rpy(
                    x=x, y=y, yaw=self.inward_yaw, reference_frame=surface
                ),
                world.root,
            )
        )


# %% the object to take


@dataclass(kw_only=True)
class TableObject:
    """
    An object on the dining table, and what the robot calls it.
    """

    annotation: HasRootBody
    """
    The object in the world model.
    """

    spoken_name: str
    """
    The class of the object, as the robot says it.
    """

    @classmethod
    def from_annotation(cls, *, annotation: HasRootBody) -> TableObject:
        """
        :param annotation: An object of the world model.
        :return: The object, called by the words of its class name.
        """
        words = re.sub(r"(?<!^)(?=[A-Z])", " ", type(annotation).__name__)
        return cls(annotation=annotation, spoken_name=words.lower())


# %% the demonstration


@dataclass(kw_only=True)
class RawPlacingInShelfDemonstration(RawDemonstration):
    """
    The HSR takes an object from the dining table and puts it at :attr:`shelf_spot` on
    the shelf layer :attr:`shelf_layer_index` of the cupboard.
    """

    ros_node_name: str = "hsr_pick_and_place_shelf_better_raw_demo"

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=3.6, y=5.705, yaw=np.pi
        )
    )
    """
    Where the simulated HSR stands before the plan begins: before the dining table,
    facing it.

    The real robot starts where it stands.
    """

    trash_can_spot: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=2.4, y=4.85)
    )
    """
    Where the trash can of the kitchen stands, beside the dining table.
    """

    cereal_spot: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=0.1, y=-0.2, yaw=np.deg2rad(0))
    )
    """
    Where the cereal stands on the dining table, in the frame of the table's top.
    """

    shelf_layer_index: int = 1
    """
    Which shelf layer the object is put on, counted from 0 at the bottom.
    """

    shelf_spot: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=-0.08, y=0.0)
    )
    """
    Where on the shelf layer the object is put, in the layer's frame, whose x axis
    points into the cupboard.
    """

    standing_distance: float = 0.7
    """
    How far the robot's base stands from the object it takes, in meters.
    """

    backing_away_distance: float = 0.2
    """
    How far the robot drives back from the table with the object, in meters.
    """

    shelf_standing_distance: float = 0.75
    """
    How far before the front edge of the layer the robot stands to put the object on it,
    in meters.
    """

    shelf_lining_up_distance: float = 1.2
    """
    How far before the front edge of the layer the robot lines up with the opening, in
    meters.
    """

    table_survey_height: float = 0.4
    """
    How far above the top of the dining table the robot looks for objects, in meters.
    """

    look_height_above_surface: float = 0.1
    """
    How high above the dining table the robot looks, in meters.
    """

    camera_settling_time: float = 2.0
    """
    How long the robot waits after looking at the table before it perceives, in seconds.
    """

    seen_object_width: float = 0.06
    """
    The width and depth of the box an unmeasured seen object is spawned as, in meters.
    """

    seen_object_height: float = 0.2
    """
    The height of the box an unmeasured seen object is spawned as, in meters.
    """

    # %% the scene

    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(DiningTable))

    def populate_scene(self, world: World) -> None:
        """
        Moves the trash can of the kitchen to :attr:`trash_can_spot`.
        """
        [trash_can] = world.get_semantic_annotations_by_type(TrashCan)
        body = trash_can.root
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        with world.modify_world():
            world.remove_connection(body.parent_connection)
            world.add_connection(
                FixedConnection(
                    parent=world.root,
                    child=body,
                    parent_T_connection_expression=HomogeneousTransformationMatrix.from_xyz_rpy(
                        x=self.trash_can_spot.x,
                        y=self.trash_can_spot.y,
                        z=-body_box.min_z,
                        yaw=self.trash_can_spot.yaw,
                        reference_frame=world.root,
                    ),
                )
            )

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RawDemonstration.acquire_world` does, with the shelf
        layers' surfaces and the cereal if the robot needs it to be there.
        """
        world = super().acquire_world()
        with world.modify_world():
            for layer in self.find_shelf_layers(world=world):
                if layer.supporting_surface is None:
                    layer.calculate_supporting_surface()
        # Before the physics starts: what is added later falls through the floor.
        if self.runs_in_simulation or not self.perception:
            self.stand_cereal_on_table(world=world)
        return world

    def stand_cereal_on_table(self, *, world: World) -> None:
        """
        Stands the cereal at :attr:`cereal_spot`, spawning it unless the world holds it.

        :param world: The world the plan is performed in.
        """
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        name = SceneBody.CEREAL.value
        if world.is_kinematic_structure_entity_in_world_by_name(name):
            cereal = world.get_semantic_annotation_by_name(name)
        else:
            cereal = self.spawn_graspable(
                world=world,
                annotation_type=BreakfastCereal,
                name=name,
                mesh_file=SceneFile.CEREAL,
            )
        cereal.root.parent_connection.origin = world.transform(
            self.cereal_spot.compute_resting_pose(
                surface=dining_table.root, body=cereal.root
            ),
            world.root,
        ).homogeneous_matrix
        self.allow_touching(world=world, bodies=[cereal.root])

    @staticmethod
    def find_shelf_layers(*, world: World) -> list[ShelfLayer]:
        """
        :param world: The kitchen.
        :return: The shelf layers of the cupboard, from the lowest up.
        """
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD.value)
        return sorted(
            cupboard.get_objects_of_type(ShelfLayer),
            key=lambda layer: float(layer.root.global_pose.z),
        )

    # %% perceiving

    def compute_table_region(self, *, world: World) -> VolumetricBoundingBox:
        """
        :param world: The kitchen.
        :return: The space above the dining table, :attr:`table_survey_height` high, in
            the world frame.
        """
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        table_box = dining_table.root.collision.as_bounding_box_collection_in_frame(
            world.root
        ).bounding_box()
        return VolumetricBoundingBox(
            origin=HomogeneousTransformationMatrix(reference_frame=world.root),
            min_x=table_box.min_x,
            min_y=table_box.min_y,
            min_z=table_box.max_z,
            max_x=table_box.max_x,
            max_y=table_box.max_y,
            max_z=table_box.max_z + self.table_survey_height,
        )

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Park the arm, lower the torso and look at the dining table from where the robot
        stands.
        """
        world = context.world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        region = self.compute_table_region(world=world)
        return self.build_sequence_statechart(
            context=context,
            steps=[
                MoveTorsoAction(torso_state=TorsoState.LOW),
                ParkArmsAction(arms=robot.all_arms),
                LookAtAction(
                    look_target=Pose.from_xyz_rpy(
                        x=(region.min_x + region.max_x) / 2,
                        y=(region.min_y + region.max_y) / 2,
                        z=region.min_z + self.look_height_above_surface,
                        reference_frame=world.root,
                    )
                ),
            ],
        )

    def perceive_table_objects(self, *, world: World) -> list[TableObject]:
        """
        :param world: The world the plan is performed in, the robot looking at the
            table.
        :return: The objects the robot sees on the dining table: those of the world
            model in view in simulation, else what RoboKudo sees.
        """
        if not self.runs_in_simulation:
            return self.spawn_robokudo_objects(world=world)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        visible_bodies = PerceptionQuery(
            semantic_annotation=IsGraspable,
            region=self.compute_table_region(world=world),
            robot=robot,
            world=world,
        ).from_world()
        return [
            TableObject.from_annotation(annotation=annotation)
            for annotation in world.get_semantic_annotations_by_type(IsGraspable)
            if annotation.root in visible_bodies
        ]

    @staticmethod
    def hide_old_robokudo() -> None:
        """
        Removes the standalone robokudo of ``~/robokudo_ws``, which shadows the one of
        this repository, from the import path.
        """
        sys.path[:] = [
            path
            for path in sys.path
            if "robokudo_ws/build/robokudo/src" not in path
            and "robokudo_ws/install/robokudo/lib" not in path
        ]
        for module_name, module in list(sys.modules.items()):
            if module_name.split(".")[0] == "robokudo" and "robokudo_ws" in str(
                vars(module).get("__file__", "")
            ):
                del sys.modules[module_name]

    def spawn_robokudo_objects(self, *, world: World) -> list[TableObject]:
        """
        Puts a body ``seen_<class>_<n>`` where RoboKudo sees each object on the dining
        table, moving the body if an earlier run left it in the world.

        :param world: The world the plan is performed in.
        :return: The objects, in the order RoboKudo answers them.
        """
        self.hide_old_robokudo()
        from robokudo_msgs.msg import ObjectDesignator

        region = self.compute_table_region(world=world)
        designators = RoboKudoQuerying(ros_node=self.ros_node).ask(ObjectDesignator())
        seen_count_by_class = Counter()
        table_objects = []
        for designator in designators:
            if not designator.pose:
                continue
            pose = world.transform(
                RoboKudoQuerying.pose_in(world, designator.pose[0]), world.root
            )
            if not region.contains(pose.position):
                continue
            name = f"seen_{designator.type}_{seen_count_by_class[designator.type]}"
            seen_count_by_class[designator.type] += 1
            if world.is_kinematic_structure_entity_in_world_by_name(name):
                annotation = world.get_semantic_annotation_by_name(name)
                annotation.root.parent_connection.origin = pose.homogeneous_matrix
            else:
                category = DetectedObjectCategory.categorize(class_name=designator.type)
                annotation = category.get_annotation_specification(
                    name=name,
                    root_specification=self.create_seen_body_specification(
                        name=name, designator=designator
                    ),
                ).spawn(world, parent_T_self=pose.homogeneous_matrix)
            table_objects.append(
                TableObject(
                    annotation=annotation,
                    spoken_name=designator.type.replace("_", " "),
                )
            )
        return table_objects

    def create_seen_body_specification(
        self, *, name: str, designator: ObjectDesignator
    ) -> BodySpecification:
        """
        :param name: The name of the body.
        :param designator: What RoboKudo answered for the object.
        :return: The body, free to move: the textured mesh of its class, else a box as
            large as RoboKudo measured it, else one of :attr:`seen_object_width` and
            :attr:`seen_object_height`.
        """
        from perception.robot.perception_m1_robokudo.textured_objects import (
            TexturedObject,
        )

        if designator.type in set(TexturedObject):
            return BodySpecification.mesh(
                name,
                str(TexturedObject(designator.type).mesh_file),
                connection_specification=Connection6DoFSpecification(),
            )
        size = Scale(
            x=self.seen_object_width,
            y=self.seen_object_width,
            z=self.seen_object_height,
        )
        if designator.shape_size:
            dimensions = designator.shape_size[0].dimensions
            size = Scale(x=dimensions.x, y=dimensions.y, z=dimensions.z)
        return BodySpecification.box(
            name, size, connection_specification=Connection6DoFSpecification()
        )

    # %% the plan

    def perform_plan(self, world: World) -> None:
        """
        Takes the first object the robot perceives on the dining table, or the cereal if
        it does not perceive, to the shelf; stops if it perceives nothing.
        """
        if not self.perception:
            cereal = world.get_semantic_annotation_by_name(SceneBody.CEREAL.value)
            self.shelve(
                world=world,
                table_object=TableObject.from_annotation(annotation=cereal),
            )
            return
        super().perform_plan(world)
        time.sleep(self.camera_settling_time)
        table_objects = self.perceive_table_objects(world=world)
        if not table_objects:
            self.ros_node.get_logger().warning(Announcement.NOTHING_PERCEIVED.value)
            if self.talking:
                self.execute_steps(
                    world=world,
                    steps=self.create_saying_steps(
                        sentence=Announcement.NOTHING_PERCEIVED.value
                    ),
                )
            return
        self.shelve(world=world, table_object=table_objects[0])

    def shelve(self, *, world: World, table_object: TableObject) -> None:
        """
        Carries ``table_object`` from the dining table to the shelf.

        :param world: The world the plan is performed in.
        :param table_object: The object the robot takes.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        graspable = table_object.annotation
        object_position = graspable.root.global_pose.position.to_np()
        robot_position = robot.root.global_pose.position.to_np()
        approach = Pose.from_xyz_rpy(
            x=float(object_position[0]),
            y=float(object_position[1]),
            z=float(object_position[2]),
            yaw=float(
                np.arctan2(
                    object_position[1] - robot_position[1],
                    object_position[0] - robot_position[0],
                )
            ),
            reference_frame=world.root,
        )
        standing_pose = self.compute_reaching_pose(
            target_pose=approach, distance=self.standing_distance
        )
        [grasp] = GraspsByCloseness(
            graspable=graspable, standing_position=standing_pose, number_of_grasps=1
        )()
        self.execute_steps(
            world=world,
            steps=self.create_shelving_steps(
                table_object=table_object,
                grasp=grasp,
                arm=arm,
                standing_pose=standing_pose,
                backing_away_pose=self.compute_reaching_pose(
                    target_pose=approach,
                    distance=self.standing_distance + self.backing_away_distance,
                ),
            ),
        )

    def create_shelving_steps(
        self,
        *,
        table_object: TableObject,
        grasp: GraspCandidate,
        arm: Arm,
        standing_pose: Pose2D,
        backing_away_pose: Pose2D,
    ) -> list[StatechartNode]:
        """
        :param table_object: The object the robot takes.
        :param grasp: The grasp the object is taken by.
        :param arm: The arm that takes the object.
        :param standing_pose: Where the robot stands to take the object.
        :param backing_away_pose: Where the robot drives back to with the object.
        :return: The steps taking the object and setting it down on the shelf layer;
            the robot may touch the object while it holds it.
        """
        graspable = table_object.annotation
        world = graspable.root._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        layer = self.find_shelf_layers(world=world)[self.shelf_layer_index]
        cupboard = world.get_semantic_annotation_by_name(SceneBody.CUPBOARD.value)
        opening = world.transform(
            cupboard.hole_direction, layer.supporting_surface
        ).to_np()[:2]
        front = LayerFront(
            layer=layer, opening_direction=opening / np.linalg.norm(opening)
        )
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        holding_steps = [
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=backing_away_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
            NavigateAction(planar_goal_pose=lining_up_pose),
            NavigateAction(
                planar_goal_pose=front.compute_standing_pose(
                    distance=self.shelf_standing_distance
                )
            ),
            *self.create_saying_steps(
                sentence=Announcement.PUTTING_IN_SHELF.format(
                    object_name=table_object.spoken_name
                )
            ),
            PlaceAction(
                arm=arm,
                graspable=graspable,
                goal_pose=self.compute_shelf_pose(grasp=grasp, front=front),
            ),
        ]
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=standing_pose),
            *self.create_saying_steps(
                sentence=Announcement.PICKING_UP.format(
                    object_name=table_object.spoken_name
                )
            ),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            BaseHoldingPickUpAction(
                grasp_candidate=grasp,
                arm=arm,
                position_threshold=self.grasp_position_threshold,
            ),
            Parallel(
                nodes=[
                    Sequence(nodes=holding_steps),
                    UpdateTemporaryCollisionRules(
                        temporary_rules=[
                            AllowCollisionBetweenGroups(
                                body_group_a=list(robot.bodies_with_collision),
                                body_group_b=[graspable.root],
                            )
                        ]
                    ),
                ]
            ),
            ParkArmsAction(arms=[arm]),
            NavigateAction(planar_goal_pose=lining_up_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def compute_reaching_pose(self, *, target_pose: Pose, distance: float) -> Pose2D:
        """
        :param target_pose: What the robot reaches for, in the world frame.
        :param distance: How far the base stands behind ``target_pose``, in meters.
        :return: Where the robot's base stands, ``distance`` behind ``target_pose``
            along its x axis and facing along that axis.
        """
        return Pose2D.from_pose(
            (
                target_pose.homogeneous_matrix
                @ HomogeneousTransformationMatrix.from_xyz_rpy(x=-distance)
            ).pose
        )

    def compute_shelf_pose(self, *, grasp: GraspCandidate, front: LayerFront) -> Pose:
        """
        :param grasp: The grasp the object is held by.
        :param front: The front of the layer the object is put on.
        :return: The pose of the object standing at :attr:`shelf_spot`, in the world
            frame, turned so that the hand holding it points into the cupboard.
        """
        layer_body = front.layer.root
        world = layer_body._world
        approach_x, approach_y = grasp.grasp_pose.to_np()[:2, 0]
        spot = SpotOnSurface(
            x=self.shelf_spot.x,
            y=self.shelf_spot.y,
            yaw=front.inward_yaw - float(np.arctan2(approach_y, approach_x)),
        )
        return world.transform(
            spot.compute_resting_pose(surface=layer_body, body=grasp.graspable.root),
            world.root,
        )


# %% running the demonstration


def main(
    execution: ExecutionMode = ExecutionMode.PHYSICS_SIMULATION,
    talking: bool = False,
    perception: bool = False,
    headless: bool = False,
    collision_avoidance: bool = True,
    scene_joints_movable: bool = False,
) -> World:
    """
    Run the demonstration.

    :param execution: What performs the plan: MuJoCo, no physics, or the real robot.
    :param talking: Whether the robot says what it is about to do.
    :param perception: Whether the robot looks for the object it takes.
    :param headless: Whether MuJoCo runs without a window.
    :param collision_avoidance: Whether the motions avoid collisions.
    :param scene_joints_movable: Whether the furniture's joints can move.
    :return: The world the HSR put the object into the cupboard in.
    """
    parameters = RunParameters(
        execution=execution,
        talking=talking,
        perception=perception,
        headless=headless,
        collision_avoidance=collision_avoidance,
        scene_joints_movable=scene_joints_movable,
    )
    return RawPlacingInShelfDemonstration.from_parameters(parameters=parameters).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__". The
    # hyphen in this file's name rules out an import statement.
    importlib.import_module("demo_pick_and_place_shelf_better-raw").main(
        **vars(RunParameters.from_command_line())
    )
