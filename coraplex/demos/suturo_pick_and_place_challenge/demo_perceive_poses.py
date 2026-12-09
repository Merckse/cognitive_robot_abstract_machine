"""
The HSR looks at the dining table from where it stands, logs the pose of every object
its perception sees there, in the world frame and in the frame of its base, and spawns
each of them into the world where it sees it, to check the poses FoundationPose
estimates. The robot does not drive and grasps nothing.

Run it from this folder, on the real HSR with Giskard and RoboKudo running and Giskard
started with this folder on its ``PYTHONPATH``::

    python demo_perceive_poses.py
"""

from __future__ import annotations

import time
from collections import Counter
from dataclasses import dataclass, field

import numpy as np
from coraplex.perception import RoboKudoQuerying
from coraplex.querying.grasp_closeness import GraspsByCloseness
from coraplex.robot_plans.actions.core.navigation import LookAtAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.semantic_annotations import DiningTable
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.world_description.geometry import Scale
from typing_extensions import TYPE_CHECKING

from demo_pick_and_place_m1 import (
    ObjectSurvey,
    PickAndPlaceDemonstration,
    RoboKudoSurvey,
    SceneBody,
    SeenObject,
)
from hsr_gripper import HsrRealRobotPlanExecutor
from perception.robot.perception_m1_robokudo.textured_objects import TexturedObject

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import StatechartContext
    from cramph.node import StatechartNode
    from cramph.statechart import Statechart
    from semantic_digital_twin.semantic_annotations.mixins import HasRootBody
    from semantic_digital_twin.world import World
    from semantic_digital_twin.world_description.world_entity import Body

# %% a seen object in the world


@dataclass(kw_only=True)
class SeenTableObject:
    """
    An object the robot sees on the dining table, and the object of the world that
    stands for it.
    """

    seen_object: SeenObject
    """
    The object as the robot's perception names and poses it.
    """

    world_object: HasRootBody
    """
    The object of the world put where it is seen.
    """


# %% what RoboKudo answered


@dataclass(kw_only=True)
class RecordingRoboKudoQuerying(RoboKudoQuerying):
    """
    A :class:`RoboKudoQuerying` that keeps what RoboKudo answered last.
    """

    last_answer: list[ObjectDesignator] = field(default_factory=list)
    """
    The object designators of the last answer.
    """

    def ask(self, requested: ObjectDesignator) -> list[ObjectDesignator]:
        self.last_answer = super().ask(requested)
        return self.last_answer


# %% looking at the dining table


@dataclass(kw_only=True)
class TableViewingDemonstration(PickAndPlaceDemonstration):
    """
    The HSR lowers its torso and looks at the dining table from where it stands, before
    it performs the rest of its plan.
    """

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Look at the dining table from where the robot stands, the first part of the plan
        :meth:`perform_plan` performs.
        """
        return self.build_sequence_statechart(
            context=context, steps=self.create_table_viewing_steps(world=context.world)
        )

    def create_table_viewing_steps(self, *, world: World) -> list[StatechartNode]:
        """
        :param world: The world the plan is performed in.
        :return: The steps parking the arm, lowering the torso and looking at the dining
            table, without moving the base.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        return [
            ParkArmsAction(arms=robot.all_arms),
            MoveTorsoAction(torso_state=TorsoState.LOW),
            LookAtAction(
                look_target=self.find_dining_table_area(
                    world=world
                ).compute_look_target(
                    height_above_bottom=self.look_height_above_surface
                )
            ),
        ]

    def take_table_object(
        self, *, world: World, table_object: HasRootBody, object_name: str
    ) -> None:
        """
        Picks ``table_object`` up from the dining table as
        :meth:`PickAndPlaceDemonstration.create_taking_steps` does, standing
        :attr:`standing_distance` before it on the line from the robot to the object,
        whichever way the object is turned.

        :param world: The world the plan is performed in.
        :param table_object: The object the robot picks up.
        :param object_name: The spoken name of the object.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        object_position = table_object.root.global_pose.position.to_np()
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
        taking_pose = self.compute_reaching_pose(
            target_pose=approach, distance=self.standing_distance
        )
        backing_away_pose = self.compute_reaching_pose(
            target_pose=approach,
            distance=self.standing_distance + self.backing_away_distance,
        )
        [grasp] = GraspsByCloseness(
            graspable=table_object, standing_position=taking_pose, number_of_grasps=1
        )()
        self.execute_steps(
            world=world,
            steps=self.create_taking_steps(
                standing_pose=taking_pose,
                backing_away_pose=backing_away_pose,
                grasp=grasp,
                arm=arm,
                object_name=object_name,
            ),
        )


# %% the demonstration


@dataclass(kw_only=True)
class PosePerceivingDemonstration(TableViewingDemonstration):
    """
    The HSR looks at the dining table, logs the pose of each object it sees there and,
    in a real run, spawns each of them into the world where it sees it.
    """

    ros_node_name: str = "hsr_perceive_poses_demo"
    """
    Name of the node this demonstration registers.
    """

    camera_settling_time: float = 2.0
    """
    How long the robot waits after looking at the dining table before it asks its
    perception, in seconds, so the camera image shows the table at rest.
    """

    seen_object_width: float = 0.06
    """
    The width and depth of the box a seen object is spawned as, in meters.
    """

    seen_object_height: float = 0.2
    """
    The height of the box a seen object is spawned as, in meters.
    """

    def is_scene_populated(self, world: World) -> bool:
        """
        Unlike :meth:`PickAndPlaceDemonstration.is_scene_populated`, finds the scene by
        its dining table, since a real run holds no cereal until it sees one.
        """
        return bool(world.get_semantic_annotations_by_type(DiningTable))

    def populate_scene(self, world: World) -> None:
        """
        Unlike :meth:`PickAndPlaceDemonstration.populate_scene`, leaves the cereal and
        the chips out in a real run, which holds only the objects the robot sees.
        """
        super().populate_scene(world)
        if self.runs_in_simulation:
            return
        with world.modify_world():
            for scene_body in (SceneBody.CEREAL, SceneBody.CHIPS):
                table_object = world.get_semantic_annotation_by_name(scene_body)
                world.remove_semantic_annotation(table_object)
                world.remove_connection(table_object.root.parent_connection)
                world.remove_kinematic_structure_entity(table_object.root)

    def perform_plan(self, world: World) -> None:
        """
        Looks at the dining table as :meth:`RobotDemonstration.perform_plan` does, then
        logs the pose of each object the robot sees there and, in a real run, spawns
        each of them into the world where it sees it.
        """
        super(PickAndPlaceDemonstration, self).perform_plan(world)
        self.perceive_table_objects(world=world)

    def create_object_survey(self, *, world: World) -> ObjectSurvey:
        """
        Unlike :meth:`PickAndPlaceDemonstration.create_object_survey`, keeps RoboKudo's
        last answer in a real run, for the sizes it measured.
        """
        if self.runs_in_simulation:
            return super().create_object_survey(world=world)
        return RoboKudoSurvey(
            querying=RecordingRoboKudoQuerying(ros_node=self.ros_node), world=world
        )

    def perceive_table_objects(self, *, world: World) -> list[SeenTableObject]:
        """
        Logs the pose of each object the robot sees on the dining table and, in a real
        run, puts each of them into the world where it sees it.

        :param world: The world the plan is performed in, the robot looking at the
            table.
        :return: The objects put into the world, in the order they are seen; none in a
            simulated run.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        time.sleep(self.camera_settling_time)
        survey = self.create_object_survey(world=world)
        seen_objects = survey.survey_objects(
            area=self.find_dining_table_area(world=world)
        )
        logger = self.ros_node.get_logger()
        logger.info(f"Seen {len(seen_objects)} objects on the dining table.")
        for seen_object in seen_objects:
            logger.info(
                self.describe_seen_pose(seen_object=seen_object, base=robot.root)
            )
        if self.runs_in_simulation:
            return []
        return self.place_seen_objects(
            seen_objects=seen_objects,
            designators=survey.querying.last_answer,
            world=world,
        )

    def compute_object_transform(
        self, *, seen_object: SeenObject, world: World
    ) -> HomogeneousTransformationMatrix:
        """
        :param seen_object: An object the robot sees.
        :param world: The world the plan is performed in.
        :return: Where the body of ``seen_object`` is put, in the world frame: the pose
            it is seen at.
        """
        return seen_object.pose.homogeneous_matrix

    def place_seen_objects(
        self,
        *,
        seen_objects: list[SeenObject],
        designators: list[ObjectDesignator],
        world: World,
    ) -> list[SeenTableObject]:
        """
        Puts a body for each seen object at :meth:`compute_object_transform`, named
        ``seen_<class>_<n>`` with ``n`` counting the objects of that class: moves the
        body if the world holds it from an earlier look, else spawns it with the shape
        :meth:`create_seen_body_specification` gives, annotated with the object's
        category.

        :param seen_objects: The objects the robot sees, posed in the world frame.
        :param designators: What RoboKudo answered for ``seen_objects``.
        :param world: The world the plan is performed in.
        :return: Each seen object with the annotation of its body.
        """
        logger = self.ros_node.get_logger()
        seen_count_by_class = Counter()
        placed_objects = []
        for seen_object in seen_objects:
            name = (
                f"seen_{seen_object.class_name}_"
                f"{seen_count_by_class[seen_object.class_name]}"
            )
            seen_count_by_class[seen_object.class_name] += 1
            world_T_object = self.compute_object_transform(
                seen_object=seen_object, world=world
            )
            if world.is_kinematic_structure_entity_in_world_by_name(name):
                world.get_kinematic_structure_entity_by_name(
                    name
                ).parent_connection.origin = world_T_object
                logger.info(f"Moved {name} to where it is seen.")
                placed_objects.append(
                    SeenTableObject(
                        seen_object=seen_object,
                        world_object=world.get_semantic_annotation_by_name(name),
                    )
                )
                continue
            world_object = seen_object.category.get_annotation_specification(
                name=name,
                root_specification=self.create_seen_body_specification(
                    name=name,
                    seen_object=seen_object,
                    designators=designators,
                    world=world,
                ),
            ).spawn(world, parent_T_self=world_T_object)
            logger.info(f"Spawned {name} where it is seen.")
            placed_objects.append(
                SeenTableObject(seen_object=seen_object, world_object=world_object)
            )
        return placed_objects

    def create_seen_body_specification(
        self,
        *,
        name: str,
        seen_object: SeenObject,
        designators: list[ObjectDesignator],
        world: World,
    ) -> BodySpecification:
        """
        :param name: The name of the body.
        :param seen_object: An object the robot sees.
        :param designators: What RoboKudo answered for the objects the robot sees.
        :param world: The world the plan is performed in.
        :return: The body of ``seen_object``, free to move: the mesh FoundationPose
            poses its class with, else a box as large as RoboKudo measured it, else a
            box of :attr:`seen_object_width` and :attr:`seen_object_height`.
        """
        if seen_object.class_name in set(TexturedObject):
            return BodySpecification.mesh(
                name,
                str(TexturedObject(seen_object.class_name).mesh_file),
                connection_specification=Connection6DoFSpecification(),
            )
        size = self.find_measured_size(
            seen_object=seen_object, designators=designators, world=world
        )
        if size is None:
            size = Scale(
                x=self.seen_object_width,
                y=self.seen_object_width,
                z=self.seen_object_height,
            )
        return BodySpecification.box(
            name, size, connection_specification=Connection6DoFSpecification()
        )

    @staticmethod
    def find_measured_size(
        *, seen_object: SeenObject, designators: list[ObjectDesignator], world: World
    ) -> Scale | None:
        """
        :param seen_object: An object the robot sees.
        :param designators: What RoboKudo answered for the objects the robot sees.
        :param world: The world the plan is performed in.
        :return: The size RoboKudo measured for the answer of the class of
            ``seen_object`` posed nearest to it, or ``None`` if it measured none.
        """
        seen_position = seen_object.pose.position.to_np()[:3]
        measured = [
            designator
            for designator in designators
            if designator.type == seen_object.class_name
            and designator.pose
            and designator.shape_size
        ]
        if not measured:
            return None
        nearest = min(
            measured,
            key=lambda designator: np.linalg.norm(
                world.transform(
                    RoboKudoQuerying.pose_in(world, designator.pose[0]), world.root
                ).position.to_np()[:3]
                - seen_position
            ),
        )
        dimensions = nearest.shape_size[0].dimensions
        return Scale(x=dimensions.x, y=dimensions.y, z=dimensions.z)

    @staticmethod
    def describe_seen_pose(*, seen_object: SeenObject, base: Body) -> str:
        """
        :param seen_object: An object the robot sees.
        :param base: The body of the robot whose frame the pose is also given in.
        :return: The class of ``seen_object`` and its position in meters and
            orientation in degrees, in the world frame and in the frame of ``base``.
        """
        world_pose = seen_object.pose
        base_pose = base._world.transform(world_pose, base)
        return (
            f"{seen_object.class_name}: world "
            f"{PosePerceivingDemonstration.format_pose(pose=world_pose)}, base "
            f"{PosePerceivingDemonstration.format_pose(pose=base_pose)}"
        )

    @staticmethod
    def format_pose(*, pose: Pose) -> str:
        """
        :param pose: A pose.
        :return: The position of ``pose`` in meters and its roll, pitch and yaw in
            degrees, rounded for reading.
        """
        position = [round(float(value), 3) for value in (pose.x, pose.y, pose.z)]
        orientation = [
            round(float(np.degrees(float(value))), 1)
            for value in (pose.roll, pose.pitch, pose.yaw)
        ]
        return f"xyz={position} rpy_deg={orientation}"


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = HsrRealRobotPlanExecutor,
    collision_avoidance: bool = True,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR looked at the dining table in.
    """
    return PosePerceivingDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_perceive_poses

    demo_perceive_poses.main()
