"""
The HSR navigates from one piece of furniture to another in the kitchen environment,
in MuJoCo.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import trimesh
from typing_extensions import TYPE_CHECKING

from coraplex.demonstrations import RobotDemonstration
from coraplex.locations.locations import ReachabilityLocation
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PhysicallySimulatedPlanExecutor
from coraplex.robot_plans.actions.core.navigation import (
    PathPlanningNavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood.entity_query_language.factories import a, variable
from krrood.entity_query_language.query.match import Match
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
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cereal,
    DiningTable,
    Floor,
    Pringles,
    TrashCan,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import Cylinder, Mesh
from semantic_digital_twin.world_description.shape_collection import ShapeCollection

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from krrood.entity_query_language.core.variable import Variable
    from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification,
    )
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body

# %% the scene


class SceneFile(PathEnumeration):
    """
    The files the objects of the scene are built from, under the coraplex resources.
    """

    CEREAL = (
        Path(__file__).resolve().parents[2]
        / "resources"
        / "objects"
        / "breakfast_cereal.stl"
    )
    """
    The mesh of the cereal box.
    """


class SceneBody(StrEnum):
    """
    The names of the scene's bodies the demonstration relies on.
    """

    KITCHEN_SURFACE = "sideboard"
    """
    The worktop of the kitchen island.
    """

    CUPBOARD = "cupboard"
    """
    The cupboard with shelves behind two doors, in the office beside the dining table.
    """

    CHIPS = "chips"
    """
    The chips can standing on the dining table.
    """

    CEREAL = "cereal"
    """
    The cereal box standing on the dining table.
    """


# %% the demonstration


@dataclass(kw_only=True)
class NavigationDemonstration(RobotDemonstration):
    """
    The HSR lowers its torso, parks its arm and drives to the dining table, then raises
    its torso and drives on to the cupboard.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot that drives.
    """

    ros_node_name: str = "hsr_furniture_navigation_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor
    """
    The executor running the plan, which performs it in MuJoCo.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(x=0, y=0)
    )
    """
    Where the HSR stands before the plan begins.
    """

    trash_can_spot: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=2.4, y=4.85)
    )
    """
    Where the trash can stands: in the office, against the middle wall just south of the
    dining table, with room east of it for the robot.
    """

    chips_start: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=0.15, y=0.2)
    )
    """
    Where the chips stand on the dining table, in the frame of the table's top, whose
    x-axis points east to the open side of the room: near that edge, north of the middle.
    """

    chips_diameter: float = 0.075
    """
    The diameter of the chips can, about that of a Pringles can, in meters.
    """

    chips_height: float = 0.23
    """
    The height of the chips can, in meters.
    """

    chips_collision_sections: int = 16
    """
    How many flat sides the prism has that stands in for the chips can in collisions.
    MuJoCo keeps a cylinder standing on a box from resting flat, so the can would tip
    over on the dining table; a prism stands still on it.
    """

    cereal_start: Pose2D = field(
        default_factory=lambda: Pose2D.from_xy_yaw(x=0.15, y=-0.2)
    )
    """
    Where the cereal stands on the dining table, in the frame of the table's top: near
    the east edge, south of the middle.
    """

    obstacle_clearance: float = 0.1
    """
    How much further than its base radius the HSR keeps away from furniture and walls, in
    meters, along its whole drive, so that its parked arm passes them too.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(
            SceneBody.KITCHEN_SURFACE
        )

    def populate_scene(self, world: World) -> None:
        """
        Unlike :meth:`RobotDemonstration.populate_scene`, moves the trash can to
        :attr:`trash_can_spot`, next to the dining table, and stands the chips and the
        cereal on the dining table at :attr:`chips_start` and :attr:`cereal_start`.
        """
        self._move_trash_can(world)
        [dining_table] = world.get_semantic_annotations_by_type(DiningTable)
        self._stand_on_surface(
            Pringles.get_annotation_specification(
                name=SceneBody.CHIPS,
                root_specification=self._create_chips_specification(),
            ),
            dining_table.root,
            self.chips_start,
        )
        self._stand_on_surface(
            Cereal.get_annotation_specification(
                name=SceneBody.CEREAL,
                root_specification=BodySpecification.mesh(
                    SceneBody.CEREAL,
                    str(SceneFile.CEREAL),
                    connection_specification=Connection6DoFSpecification(),
                ),
            ),
            dining_table.root,
            self.cereal_start,
        )

    def _create_chips_specification(self) -> BodySpecification:
        """
        :return: The body of the chips can, free to move: it looks like a cylinder of
            :attr:`chips_diameter` and :attr:`chips_height`, and collides as a prism of
            :attr:`chips_collision_sections` sides around that cylinder.
        """
        collision_prism = Mesh.from_trimesh(
            trimesh.creation.cylinder(
                radius=self.chips_diameter / 2,
                height=self.chips_height,
                sections=self.chips_collision_sections,
            )
        )
        return BodySpecification(
            SceneBody.CHIPS,
            ShapeCollection([collision_prism]),
            visual_shapes=Cylinder(
                width=self.chips_diameter, height=self.chips_height
            ).as_shape_collection(),
            connection_specification=Connection6DoFSpecification(),
        )

    def _move_trash_can(self, world: World) -> None:
        """
        Moves the trash can of the kitchen to :attr:`trash_can_spot`.

        :param world: The scene, which holds no robot yet.
        """
        [trash_can] = world.get_semantic_annotations_by_type(TrashCan)
        with world.modify_world():
            world.remove_connection(trash_can.root.parent_connection)
            world.add_connection(
                FixedConnection(
                    parent=world.root,
                    child=trash_can.root,
                    parent_T_connection_expression=self._compute_floor_transform(
                        self.trash_can_spot, trash_can.root
                    ),
                )
            )

    @staticmethod
    def _stand_on_surface(
        specification: SemanticAnnotationWithRootSpecification,
        surface: Body,
        spot: Pose2D,
    ) -> HasRootBody:
        """
        :param specification: The object to spawn, its root free to move.
        :param surface: The body whose top the object stands on.
        :param spot: Where on the top of `surface` the object stands, and which way it
            faces, in the frame of `surface`.
        :return: The object, spawned upright on `surface` at `spot`, with the contacts a
            gripper holds it by.
        """
        world = surface._world
        standing_object = specification.spawn(world)
        ContactParameters.create_for_grasped_object().apply_to([standing_object.root])
        surface_box = surface.collision.as_bounding_box_collection_in_frame(
            surface
        ).bounding_box()
        object_box = standing_object.root.collision.as_bounding_box_collection_in_frame(
            standing_object.root
        ).bounding_box()
        resting_pose = Pose.from_xyz_rpy(
            x=spot.x,
            y=spot.y,
            z=surface_box.max_z - object_box.min_z,
            yaw=spot.yaw,
            reference_frame=surface,
        )
        standing_object.root.parent_connection.origin = world.transform(
            resting_pose, world.root
        ).homogeneous_matrix
        return standing_object

    @staticmethod
    def _compute_floor_transform(
        spot: Pose2D, body: Body
    ) -> HomogeneousTransformationMatrix:
        """
        :param spot: Where on the floor `body` stands, and which way it faces.
        :param body: A body with collision geometry, standing upright.
        :return: The pose of `body` in the world frame that puts the bottom of its
            collision geometry onto the floor at `spot`.
        """
        world = body._world
        body_box = body.collision.as_bounding_box_collection_in_frame(
            body
        ).bounding_box()
        return HomogeneousTransformationMatrix.from_xyz_rpy(
            x=spot.x,
            y=spot.y,
            z=-body_box.min_z,
            yaw=spot.yaw,
            reference_frame=world.root,
        )

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        whole HSR may touch the kitchen's floors.
        """
        world = super().acquire_world()
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[
                        floor.root
                        for floor in world.get_semantic_annotations_by_type(Floor)
                    ],
                )
            )
        return world

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        robot = context.require_extension(extension_type=RobotAccess).robot
        [arm] = robot.all_arms
        [dining_table] = context.world.get_semantic_annotations_by_type(DiningTable)
        cupboard = context.world.get_semantic_annotation_by_name(SceneBody.CUPBOARD)
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    ParkArmsAction(arms=robot.all_arms),
                    self.drive_within_reach(
                        furniture=dining_table, arm=arm, context=context
                    ),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    self.drive_within_reach(
                        furniture=cupboard, arm=arm, context=context
                    ),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                ]
            )
        )
        return statechart

    def drive_within_reach(
        self, *, furniture: HasRootBody, arm: Arm, context: StatechartContext
    ) -> Match[PathPlanningNavigateAction]:
        """
        :param furniture: What the robot drives up to.
        :param arm: The arm that is to reach the furniture from where the robot stops.
        :param context: The context of the plan, whose robot drives.
        :return: A drive along a planned path to a spot from which `arm` reaches the
            furniture's origin, each such spot tried until one can be driven to.
        """
        return a(PathPlanningNavigateAction)(
            planar_goal_pose=self.standing_poses_within_reach(
                furniture=furniture, arm=arm, context=context
            ),
            obstacle_clearance=self.obstacle_clearance,
        )

    @staticmethod
    def standing_poses_within_reach(
        *, furniture: HasRootBody, arm: Arm, context: StatechartContext
    ) -> Variable[Pose2D]:
        """
        :param furniture: What the robot is to reach.
        :param arm: The arm that is to reach the furniture.
        :param context: The context of the plan, whose robot stands there.
        :return: The poses of the robot's base from which `arm` reaches the furniture's
            origin.
        """
        return variable(
            Pose2D,
            domain=ReachabilityLocation(
                target_pose=Pose(reference_frame=furniture.root),
                arm=arm,
                context=context,
            ),
        )


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor,
    collision_avoidance: bool = True,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR drove in.
    """
    return NavigationDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    main()
