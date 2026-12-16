"""
What the plan needs from the robot's arm: picking an object up and setting it down.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import numpy as np
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.reasoning.predicates import SupportedBy
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    ShelfLayer,
    TrashCan,
)
from typing_extensions import TYPE_CHECKING

from m1.exceptions import NoFreeTableSpot, NoGraspFitsHand, ObjectNotPickedUp
from m1.scene import KitchenFurniture, KitchenScene, SpotOnSurface

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from krrood.entity_query_language.query.match import Match
    from semantic_digital_twin.robots.abstract_robot import AbstractRobot
    from semantic_digital_twin.robots.robot_parts import Arm
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world_description.world_entity import Body

# %% where an object goes


@dataclass(kw_only=True)
class PlacementTarget:
    """
    Where the robot sets an object down; the exact pose is left to the manipulation.
    """

    support: HasRootBody
    """
    What the object is set down on, such as a table or a shelf layer, or the trash can
    it is dropped into.
    """

    neighbour: HasRootBody | None = None
    """
    The object on :attr:`support` the object is set down next to; ``None`` for any free
    spot.
    """


# %% the interface


class Manipulation(ABC):
    """
    How the robot's arm handles objects.

    Its steps begin with the robot standing before the furniture, and may move the base
    from there. They end with the arm parked, so that the robot can drive on.
    """

    @abstractmethod
    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param picked_object: The object, where the robot saw it.
        :param arm: The arm that takes the object, parked and holding nothing.
        :return: The steps after which ``arm`` holds ``picked_object``, at least one.
        """

    @abstractmethod
    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param target: Where the object goes.
        :param arm: The arm that holds the object, parked.
        :return: The steps after which the object is at ``target`` and ``arm`` holds
            nothing, at least one.
        """


# %% the placeholder


class ManipulationPlaceholder(Manipulation):
    """
    Stands in for the manipulation: the robot only parks its arm, and every object stays
    where it is.
    """

    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]

    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        return [ParkArmsAction(arms=[arm])]


# %% where on a surface an object is set down


@dataclass(kw_only=True)
class SurfaceSpot:
    """
    A point on the top of a surface, in the frame of the surface's body, together with
    the direction the hand reaches it from.
    """

    surface: Body
    """
    The body whose top the object is set down on.
    """

    position: np.ndarray
    """
    The x and y of the point, in the frame of :attr:`surface`.
    """

    approach_direction: np.ndarray
    """
    The horizontal unit vector the hand moves along to reach the point, in the frame of
    :attr:`surface`.
    """

    @property
    def approach_yaw(self) -> float:
        """
        The way the hand points to reach the point, about the z axis of :attr:`surface`.
        """
        return float(np.arctan2(self.approach_direction[1], self.approach_direction[0]))

    @property
    def sideways_direction(self) -> np.ndarray:
        """
        The horizontal unit vector to the left of :attr:`approach_direction`.
        """
        return np.array([-self.approach_direction[1], self.approach_direction[0]])

    @property
    def depth_from_middle(self) -> float:
        """
        How far along :attr:`approach_direction` the point lies from the middle of
        :attr:`surface`, in meters.
        """
        box = self.surface.collision.as_bounding_box_collection_in_frame(
            self.surface
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        return float((self.position - middle) @ self.approach_direction)

    def moved_inward(self, *, depth: float) -> SurfaceSpot:
        """
        :param depth: How far to move the point along :attr:`approach_direction`, in
            meters.
        :return: The point moved ``depth`` along :attr:`approach_direction`.
        """
        return SurfaceSpot(
            surface=self.surface,
            position=self.position + depth * self.approach_direction,
            approach_direction=self.approach_direction,
        )

    def moved_beside(self, *, neighbour: HasRootBody, spacing: float) -> SurfaceSpot:
        """
        :param neighbour: An object standing on :attr:`surface`.
        :param spacing: How far from ``neighbour`` the point lies, in meters.
        :return: The point ``spacing`` beside ``neighbour``, across
            :attr:`approach_direction` and towards the middle of :attr:`surface`.
        """
        world = self.surface._world
        neighbour_position = world.transform(
            neighbour.root.global_pose, self.surface
        ).position.to_np()[:2]
        box = self.surface.collision.as_bounding_box_collection_in_frame(
            self.surface
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        towards_middle = np.sign(
            (middle - neighbour_position) @ self.sideways_direction
        )
        return SurfaceSpot(
            surface=self.surface,
            position=neighbour_position
            + (towards_middle or 1.0) * spacing * self.sideways_direction,
            approach_direction=self.approach_direction,
        )

    def compute_resting_pose(self, *, grasp: GraspCandidate) -> Pose:
        """
        :param grasp: The grasp the object is held by.
        :return: The pose, in the world frame, of the object standing on the point,
            turned so that the hand holding it points along :attr:`approach_direction`.
        """
        approach_x, approach_y = grasp.grasp_pose.to_np()[:2, 0]
        spot = SpotOnSurface(
            x=float(self.position[0]),
            y=float(self.position[1]),
            yaw=self.approach_yaw - float(np.arctan2(approach_y, approach_x)),
        )
        world = self.surface._world
        return world.transform(
            spot.compute_resting_pose(surface=self.surface, body=grasp.graspable.root),
            world.root,
        )

    def compute_standing_pose(self, *, distance: float) -> Pose2D:
        """
        :param distance: How far the robot's base stands back from the point, in meters.
        :return: Where the robot's base stands on the floor, ``distance`` back from the
            point against :attr:`approach_direction` and facing along it, in the world
            frame.
        """
        world = self.surface._world
        x, y = self.position - distance * self.approach_direction
        return Pose2D.from_pose(
            world.transform(
                Pose.from_xyz_rpy(
                    x=float(x),
                    y=float(y),
                    yaw=self.approach_yaw,
                    reference_frame=self.surface,
                ),
                world.root,
            )
        )


# %% the manipulation with the arm


@dataclass(kw_only=True)
class ArmManipulation(Manipulation):
    """
    Picks objects up and sets them down with the robot's arm, letting the robot touch
    the object while it handles it.
    """

    robot: AbstractRobot
    """
    The robot whose arm handles the objects.
    """

    scene: KitchenScene
    """
    The kitchen, which says how far the robot raises its torso for each shelf layer.
    """

    drive_threshold: float
    """
    How far the base may be from a pose it drives to, in meters and in radians, to count
    as arrived.
    """

    standing_distance: float = 0.7
    """
    How far the robot's base stands from what it reaches for in front of it, in meters.
    """

    backing_away_distance: float = 0.2
    """
    How far the robot drives back after handling an object before it parks the arm
    fully, in meters, so the arm does not sweep over the objects beside it.
    """

    shelf_standing_distance: float = 0.75
    """
    How far before the front edge of a shelf layer the robot's base stands to set an
    object down on it, in meters, so the object in the parked hand stays in front of the
    open doors.
    """

    shelf_lining_up_distance: float = 1.2
    """
    How far before the front edge of a shelf layer the robot's base lines up with the
    opening, to drive in between the open doors from straight ahead, in meters.
    """

    shelf_spot_depth: float = -0.08
    """
    How far into the cupboard from the middle of a shelf layer an object is set down, in
    meters; a negative depth is towards the opening.
    """

    table_edge_inset: float = 0.15
    """
    How far in from the edge of a table nearest to the robot an object is set down, in
    meters.
    """

    neighbour_spacing: float = 0.15
    """
    How far from its neighbour an object is set down, between their origins, in meters.
    """

    table_spot_clearance: float = 0.05
    """
    How far an object set down on a table stays from the bounding box of every other
    object standing on it, in meters, counted from a circle around the set down object.
    """

    table_spot_search_step: float = 0.02
    """
    How far apart the points are that are tried as a free spot on a table, in meters.
    """

    table_spot_reach_samples: int = 30
    """
    How many points along the straight reach from the robot to a spot on a table are
    checked to keep clear of the objects standing on it.
    """

    trash_approach_yaw: float = np.pi
    """
    Which way the robot faces the trash can to drop an object into it, as a yaw in the
    trash can's frame: from the room's side, the only one with room for the base.
    """

    drop_clearance: float = 0.05
    """
    How far above the trash can's rim the bottom of a dropped object is when it is let
    go, in meters.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters. Looser
    than the default of :class:`PickUpAction`, which the real hand did not reach with a
    box between its fingers.
    """

    grasp_depth: float = 0.01
    """
    How much further in than the middle of an object the hand grasps it, along the
    horizontal part of its approach, in meters; a grasp from above is not moved.
    """

    hand_opening: float = 0.137
    """
    How wide the robot's hand opens between its fingertips, in meters; the HSR's.
    """

    grasp_width_margin: float = 0.02
    """
    How much narrower than :attr:`hand_opening` an object is across the fingers to be
    grasped, in meters, so the open fingers pass it without touching.
    """

    held_grasps: dict[IsGraspable, GraspCandidate] = field(default_factory=dict)
    """
    The grasp each object the robot picked up and holds is held by.
    """

    def create_picking_up_steps(
        self, *, picked_object: IsGraspable, arm: Arm
    ) -> list[StatechartNode | Match]:
        object_position = picked_object.root.global_pose.position.to_np()
        robot_position = self.robot.root.global_pose.position.to_np()
        world = picked_object.root._world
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
        taking_pose = self.compute_reaching_pose(
            target_pose=approach, distance=self.standing_distance
        )
        widest_fitting_width = self.hand_opening - self.grasp_width_margin
        fitting_grasps = [
            grasp
            for grasp in GraspsByCloseness(
                graspable=picked_object,
                standing_position=taking_pose,
                number_of_grasps=None,
            )()
            if grasp.width_along_closing_axis <= widest_fitting_width
        ]
        if not fitting_grasps:
            raise NoGraspFitsHand(
                picked_object=picked_object, widest_fitting_width=widest_fitting_width
            )
        grasp = self.move_grasp_deeper(
            grasp=self.move_grasp_to_middle(grasp=fitting_grasps[0])
        )
        self.held_grasps[picked_object] = grasp
        return [
            MoveTorsoAction(torso_state=TorsoState.LOW),
            ParkArmsAction(arms=[arm]),
            self.create_drive(planar_goal_pose=taking_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PickUpAction(
                grasp_candidate=grasp,
                arm=arm,
                position_threshold=self.grasp_position_threshold,
            ),
            ParkArmsAction(arms=[arm]),
            self.create_drive(
                planar_goal_pose=self.compute_reaching_pose(
                    target_pose=approach,
                    distance=self.standing_distance + self.backing_away_distance,
                )
            ),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_placing_steps(
        self, *, held_object: IsGraspable, target: PlacementTarget, arm: Arm
    ) -> list[StatechartNode | Match]:
        if held_object not in self.held_grasps:
            raise ObjectNotPickedUp(held_object=held_object)
        grasp = self.held_grasps.pop(held_object)
        if isinstance(target.support, TrashCan):
            return self.create_dropping_steps(
                held_object=held_object, trash_can=target.support, grasp=grasp, arm=arm
            )
        if isinstance(target.support, ShelfLayer):
            return self.create_shelving_steps(
                held_object=held_object, target=target, grasp=grasp, arm=arm
            )
        spot = self.compute_table_spot(support=target.support, held_object=held_object)
        if target.neighbour is not None:
            spot = spot.moved_beside(
                neighbour=target.neighbour, spacing=self.neighbour_spacing
            )
        standing_pose = spot.compute_standing_pose(distance=self.standing_distance)
        return [
            self.create_drive(planar_goal_pose=standing_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PlaceAction(
                arm=arm,
                graspable=held_object,
                goal_pose=spot.compute_resting_pose(grasp=grasp),
            ),
            ParkArmsAction(arms=[arm]),
            self.create_drive(
                planar_goal_pose=spot.compute_standing_pose(
                    distance=self.standing_distance + self.backing_away_distance
                )
            ),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_shelving_steps(
        self,
        *,
        held_object: IsGraspable,
        target: PlacementTarget,
        grasp: GraspCandidate,
        arm: Arm,
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param target: The shelf layer the object goes on, and its neighbour there.
        :param grasp: The grasp the object is held by.
        :param arm: The arm that holds the object, parked.
        :return: The steps lining up with the opening of the cupboard, reaching in with
            the torso as high as the layer needs, setting the object down at
            :attr:`shelf_spot_depth` or beside its neighbour, and backing out.
        """
        layer = target.support
        front = self.compute_shelf_front(layer=layer)
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        standing_pose = front.compute_standing_pose(
            distance=self.shelf_standing_distance
        )
        spot = front.moved_inward(depth=self.shelf_spot_depth - front.depth_from_middle)
        if target.neighbour is not None:
            spot = spot.moved_beside(
                neighbour=target.neighbour, spacing=self.neighbour_spacing
            )
        world = layer.root._world
        [torso_state] = [
            view.torso_state
            for scene_layer, view in zip(
                self.scene.find_shelf_layers(world=world), self.scene.shelf_layer_views
            )
            if scene_layer is layer
        ]
        return [
            self.create_drive(planar_goal_pose=lining_up_pose),
            self.create_drive(planar_goal_pose=standing_pose),
            MoveTorsoAction(torso_state=torso_state),
            PlaceAction(
                arm=arm,
                graspable=held_object,
                goal_pose=spot.compute_resting_pose(grasp=grasp),
            ),
            ParkArmsAction(arms=[arm]),
            self.create_drive(planar_goal_pose=lining_up_pose),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    def create_dropping_steps(
        self,
        *,
        held_object: IsGraspable,
        trash_can: TrashCan,
        grasp: GraspCandidate,
        arm: Arm,
    ) -> list[StatechartNode | Match]:
        """
        :param held_object: The object ``arm`` holds.
        :param trash_can: The trash can the object is dropped into.
        :param grasp: The grasp the object is held by.
        :param arm: The arm that holds the object, parked.
        :return: The steps standing before the trash can from the room's side and
            letting go of the object upright over the middle of its opening.
        """
        world = trash_can.root._world
        standing_pose = self.compute_reaching_pose(
            target_pose=world.transform(
                Pose.from_xyz_rpy(
                    yaw=self.trash_approach_yaw, reference_frame=trash_can.root
                ),
                world.root,
            ),
            distance=self.standing_distance,
        )
        over_the_opening = SurfaceSpot(
            surface=trash_can.root,
            position=np.zeros(2),
            approach_direction=np.array(
                [np.cos(self.trash_approach_yaw), np.sin(self.trash_approach_yaw)]
            ),
        )
        on_the_rim = world.transform(
            over_the_opening.compute_resting_pose(grasp=grasp), trash_can.root
        )
        dropping_pose = world.transform(
            (
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    z=self.drop_clearance, reference_frame=trash_can.root
                )
                @ on_the_rim.homogeneous_matrix
            ).pose,
            world.root,
        )
        return [
            self.create_drive(planar_goal_pose=standing_pose),
            MoveTorsoAction(torso_state=TorsoState.HIGH),
            PlaceAction(arm=arm, graspable=held_object, goal_pose=dropping_pose),
            ParkArmsAction(arms=[arm]),
            MoveTorsoAction(torso_state=TorsoState.LOW),
        ]

    @staticmethod
    def compute_shelf_front(*, layer: ShelfLayer) -> SurfaceSpot:
        """
        :param layer: A shelf layer of the cupboard.
        :return: The middle of the layer's front edge, the edge the cupboard's opening
            exposes, reached from the opening.
        """
        world = layer.root._world
        cupboard = world.get_semantic_annotation_by_name(KitchenFurniture.CUPBOARD)
        opening = world.transform(cupboard.hole_direction, layer.root).to_np()[:2]
        inward = -opening / np.linalg.norm(opening)
        box = layer.root.collision.as_bounding_box_collection_in_frame(
            layer.root
        ).bounding_box()
        middle = np.array([box.min_x + box.max_x, box.min_y + box.max_y]) / 2
        corners = np.array(
            [[x, y] for x in (box.min_x, box.max_x) for y in (box.min_y, box.max_y)]
        )
        front_distance = float(((corners - middle) @ inward).min())
        return SurfaceSpot(
            surface=layer.root,
            position=middle + front_distance * inward,
            approach_direction=inward,
        )

    def compute_table_spot(
        self, *, support: HasRootBody, held_object: IsGraspable
    ) -> SurfaceSpot:
        """
        :param support: The table the object is set down on.
        :param held_object: The object that is set down.
        :return: The free point of the table's top nearest to the robot, at least
            :attr:`table_edge_inset` in from the edges and where the held object keeps
            :attr:`table_spot_clearance` from every other object on the table, there
            and on its straight way from the robot.
        :raises NoFreeTableSpot: When no point of the table is free.
        """
        surface = support.root
        world = surface._world
        box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        footprint = held_object.root.collision.as_bounding_box_collection_in_frame(
            held_object.root
        ).bounding_box()
        footprint_radius = np.hypot(footprint.width, footprint.depth) / 2
        robot_position = world.transform(
            self.robot.root.global_pose, surface
        ).position.to_np()[:2]
        lowest = np.array([box.min_x, box.min_y]) + self.table_edge_inset
        highest = np.array([box.max_x, box.max_y]) - self.table_edge_inset
        grid = np.stack(
            np.meshgrid(
                *(
                    np.append(np.arange(low, high, self.table_spot_search_step), high)
                    for low, high in zip(lowest, highest)
                )
            ),
            axis=-1,
        ).reshape(-1, 2)
        along_reach = np.linspace(0.0, 1.0, self.table_spot_reach_samples)
        reach_points = grid[:, None] + along_reach[:, None] * (
            robot_position - grid[:, None]
        )
        on_table = np.all(
            (reach_points >= [box.min_x, box.min_y])
            & (reach_points <= [box.max_x, box.max_y]),
            axis=-1,
        )
        reach_distances = np.where(
            on_table,
            self.measure_distance_to_objects_on(
                surface=surface,
                points=reach_points.reshape(-1, 2),
                held_object=held_object,
            ).reshape(on_table.shape),
            np.inf,
        )
        free_points = grid[
            reach_distances.min(axis=1) >= footprint_radius + self.table_spot_clearance
        ]
        if len(free_points) == 0:
            raise NoFreeTableSpot(table=support)
        position = free_points[
            np.argmin(np.linalg.norm(free_points - robot_position, axis=1))
        ]
        approach = position - robot_position
        return SurfaceSpot(
            surface=surface,
            position=position,
            approach_direction=approach / np.linalg.norm(approach),
        )

    @staticmethod
    def measure_distance_to_objects_on(
        *, surface: Body, points: np.ndarray, held_object: IsGraspable
    ) -> np.ndarray:
        """
        :param surface: The top of a table.
        :param points: Points on ``surface``, one per row as x and y in its frame.
        :param held_object: The object the robot holds, which is not counted.
        :return: For each point, its horizontal distance to the nearest bounding box of
            an object resting on ``surface``; infinite while nothing rests on it.
        """
        distances = np.full(len(points), np.inf)
        for graspable in surface._world.get_semantic_annotations_by_type(IsGraspable):
            if (
                graspable is held_object
                or not SupportedBy(supported=graspable.root, supporting=surface)()
            ):
                continue
            box = graspable.root.collision.as_bounding_box_collection_in_frame(
                surface
            ).bounding_box()
            outside = np.maximum(
                np.maximum(
                    np.array([box.min_x, box.min_y]) - points,
                    points - np.array([box.max_x, box.max_y]),
                ),
                0.0,
            )
            distances = np.minimum(distances, np.linalg.norm(outside, axis=1))
        return distances

    def create_drive(self, *, planar_goal_pose: Pose2D) -> NavigateAction:
        """
        :param planar_goal_pose: Where the robot's base drives to.
        :return: A new drive there, arrived within :attr:`drive_threshold`.
        """
        return NavigateAction(
            planar_goal_pose=planar_goal_pose, threshold=self.drive_threshold
        )

    def move_grasp_deeper(self, *, grasp: GraspCandidate) -> GraspCandidate:
        """
        :param grasp: A grasp of an upright object.
        :return: The grasp moved, without turning, :attr:`grasp_depth` further along the
            horizontal part of its approach; unmoved if it approaches straight down.
        """
        approach_x, approach_y = grasp.grasp_pose.to_np()[:2, 0]
        horizontal_length = float(np.hypot(approach_x, approach_y))
        if np.isclose(horizontal_length, 0.0):
            return grasp
        body = grasp.graspable.root
        return GraspCandidate(
            graspable=grasp.graspable,
            grasp_pose=(
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=self.grasp_depth * approach_x / horizontal_length,
                    y=self.grasp_depth * approach_y / horizontal_length,
                    reference_frame=body,
                )
                @ grasp.grasp_pose.homogeneous_matrix
            ).pose,
        )

    @staticmethod
    def move_grasp_to_middle(*, grasp: GraspCandidate) -> GraspCandidate:
        """
        :param grasp: A grasp of an object.
        :return: The grasp moved, without turning, to the middle of the bounding box of
            the object, whose origin may lie anywhere in or under it.
        """
        body = grasp.graspable.root
        box = body.collision.as_bounding_box_collection_in_frame(body).bounding_box()
        return GraspCandidate(
            graspable=grasp.graspable,
            grasp_pose=(
                HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=(box.min_x + box.max_x) / 2,
                    y=(box.min_y + box.max_y) / 2,
                    z=(box.min_z + box.max_z) / 2,
                    reference_frame=body,
                )
                @ grasp.grasp_pose.homogeneous_matrix
            ).pose,
        )

    @staticmethod
    def compute_reaching_pose(*, target_pose: Pose, distance: float) -> Pose2D:
        """
        :param target_pose: What the robot reaches for, in the world frame.
        :param distance: How far the base stands behind ``target_pose``, in meters.
        :return: Where the robot's base stands on the floor, ``distance`` behind
            ``target_pose`` along its x axis and facing along that axis.
        """
        return Pose2D.from_pose(
            (
                target_pose.homogeneous_matrix
                @ HomogeneousTransformationMatrix.from_xyz_rpy(x=-distance)
            ).pose
        )
