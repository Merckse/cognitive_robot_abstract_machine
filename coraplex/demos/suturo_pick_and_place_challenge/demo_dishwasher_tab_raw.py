"""
The HSR, standing before the coffee table, takes a tab that exists only in the world
model from the table corner nearest to it and parks its arm with it. It neither drives,
talks nor perceives.

Run it from this folder, in simulation::

    python demo_dishwasher_tab_raw.py

On the real HSR, start Giskard with this folder on its ``PYTHONPATH`` and run::

    python -c "import demo_dishwasher_tab_raw as demo, hsr_gripper; \\
        demo.main(executor_type=hsr_gripper.HsrRealRobotPlanExecutor)"
"""

from __future__ import annotations

# %% imports

import sys
from dataclasses import dataclass, field
from enum import StrEnum
from pathlib import Path

import numpy as np

from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.plans.executors import PhysicallySimulatedPlanExecutor, PlanExecutor
from coraplex.robot_plans.actions.core.pick_up import PickUpAction
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.context import StatechartContext
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from cramph.composites import Sequence
from giskardpy.motion_statechart.tasks.cartesian_tasks import HoldPose
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment_new import (
    LocalizationMapKitchenEnvironment,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
    Floor,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain
from semantic_digital_twin.world_description.world_entity import Body

# The simulated tab demo imports its sibling as ``demo``.
sys.path.append(str(Path(__file__).resolve().parents[1] / "coraplex_hsr_mujoco_demo"))

from demo_dishwasher_tab import (  # noqa: E402
    DishwasherTabTransportDemonstration,
    SceneFile,
)

# %% the bodies


class RawDemoBody(StrEnum):
    """
    The names of the bodies the demonstration works with.
    """

    DISHWASHER_TAB = "dishwasher_tab"
    COFFEE_TABLE = "coffee_table"


# %% picking up


@dataclass(eq=False, repr=False, kw_only=True)
class TabPickUpAction(PickUpAction):
    """
    A :class:`PickUpAction` whose lift holds the base where it stands, so the object
    rises straight up.
    """

    def create_steps(self) -> list[StatechartNode]:
        *grasping_steps, lift = super().create_steps()
        lift.add_node(
            node=HoldPose(
                name="hold base while lifting",
                kinematic_chain=KinematicChain(
                    root=self.world.root, tip=self.robot.root
                ),
            )
        )
        return [*grasping_steps, lift]


# %% the demonstration


@dataclass(kw_only=True)
class DishwasherTabRawDemonstration(DishwasherTabTransportDemonstration):
    """
    The HSR takes the tab from above off the coffee table corner nearest to it, grasping
    it as :class:`DishwasherTabTransportDemonstration` does.
    """

    ros_node_name: str = "hsr_dishwasher_tab_raw_demo"

    collision_avoidance: bool = True

    scene_joints_movable: bool = False

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=3.7, y=2.5
        )
    )
    """
    Where the simulated HSR stands, before the coffee table and facing it; the real
    robot stays where it is.
    """

    corner_inset: float = 0.08
    """
    How far from both edges of the table corner the tab lies, in meters.
    """

    approach_clearance: float = 0.1
    """
    How far back along the approach the gripper starts its final approach, in meters:

    far enough to be reached while keeping clear of the table.
    """

    gripper_clearance: float = 0.003
    """
    How far above the table the closed gripper stays at the grasp, in meters.
    """

    grasp_position_threshold: float = 0.02
    """
    How close the hand comes to the grasp before the gripper closes, in meters.
    """

    impedance_ratio: float = 2.0

    no_slip_iterations: int = 0

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=LocalizationMapKitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(
            RawDemoBody.COFFEE_TABLE.value
        )

    def populate_scene(self, world: World) -> None:
        """
        Adds nothing: the tab is laid on the table once the robot's position is known,
        see :meth:`start_simulation`.
        """

    def acquire_world(self) -> World:
        """
        Obtain the world as :meth:`RobotDemonstration.acquire_world` does, in which the
        HSR may touch the kitchen's floors.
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

    def start_simulation(self, world: World) -> None:
        """
        Lays the tab on the coffee table first, so the physics starts with it lying
        there, then does what :meth:`RobotDemonstration.start_simulation` does.
        """
        self.lay_tab_on_table(world=world)
        super().start_simulation(world)

    def build_statechart(self, context: StatechartContext) -> Statechart:
        """
        Park the arm, raise the torso, take the tab, park the arm with it and lower the
        torso.
        """
        world = context.world
        tab = world.get_semantic_annotation_by_name(RawDemoBody.DISHWASHER_TAB.value)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        grasp = self._compute_grasp(
            standing_pose=Pose2D.from_pose(robot.root.global_pose), graspable=tab
        )
        pick_up = TabPickUpAction(
            grasp_candidate=grasp,
            arm=arm,
            position_threshold=self.grasp_position_threshold,
            approach_clearance=self.approach_clearance,
        )
        pre_grasp_pose = pick_up.grasp_pose_sequence(
            reference_T_grasp=grasp.grasp_pose,
            end_effector=arm.end_effector,
            grasp_candidate=grasp,
        ).pre_grasp
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=[arm]),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    # The pick-up lets the gripper touch anything, so it starts only
                    # once the gripper is already before the grasp.
                    FollowToolCenterPointPathAction(
                        arm=arm,
                        target_locations=PoseTrajectory(
                            poses=[world.transform(pre_grasp_pose, world.root)]
                        ),
                    ),
                    pick_up,
                    ParkArmsAction(arms=[arm]),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                ]
            )
        )
        return statechart

    def lay_tab_on_table(self, *, world: World) -> DishwasherTab:
        """
        :param world: The world the plan is performed in.
        :return: The tab, lying :attr:`corner_inset` inside the corner of the coffee
            table nearest to the robot, which the whole robot may touch; a tab left by
            an earlier run is moved there.
        """
        table = world.get_semantic_annotation_by_name(
            RawDemoBody.COFFEE_TABLE.value
        ).root
        name = RawDemoBody.DISHWASHER_TAB.value
        if world.is_kinematic_structure_entity_in_world_by_name(name):
            tab = world.get_semantic_annotation_by_name(name)
        else:
            tab = DishwasherTab.get_annotation_specification(
                name=name,
                root_specification=BodySpecification.mesh(
                    name,
                    str(SceneFile.DISHWASHER_TAB),
                    connection_specification=Connection6DoFSpecification(),
                ),
            ).spawn(world)
            ContactParameters.create_for_grasped_object().apply_to([tab.root])
            self.allow_touching_tab(tab=tab)
        tab.root.parent_connection.origin = world.transform(
            self.compute_corner_pose(table=table, tab=tab), world.root
        ).homogeneous_matrix
        return tab

    def allow_touching_tab(self, *, tab: DishwasherTab) -> None:
        """
        :param tab: The tab, which collision avoidance then ignores for the whole robot,
            also while the fingers hold it.
        """
        world = tab.root._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                AllowCollisionBetweenGroups(
                    body_group_a=robot.bodies_with_collision,
                    body_group_b=[tab.root],
                )
            )

    def compute_corner_pose(self, *, table: Body, tab: DishwasherTab) -> Pose:
        """
        :param table: The body of the coffee table.
        :param tab: The tab.
        :return: The pose, in the frame of ``table``, at which the tab rests on the
            table :attr:`corner_inset` inside the corner nearest to the robot.
        """
        world = table._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        table_box = table.collision.as_bounding_box_collection_in_frame(
            table
        ).bounding_box()
        tab_box = tab.root.collision.as_bounding_box_collection_in_frame(
            tab.root
        ).bounding_box()
        robot_position = world.transform(robot.root.global_pose, table).position.to_np()
        return Pose.from_xyz_rpy(
            x=float(np.sign(robot_position[0]) * (table_box.max_x - self.corner_inset)),
            y=float(np.sign(robot_position[1]) * (table_box.max_y - self.corner_inset)),
            z=table_box.max_z - tab_box.min_z,
            reference_frame=table,
        )


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = PhysicallySimulatedPlanExecutor,
    collision_avoidance: bool = True,
    headless: bool = False,
    scene_joints_movable: bool=False
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR picked up the tab in.
    """
    return DishwasherTabRawDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
        scene_joints_movable=scene_joints_movable
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_dishwasher_tab_raw

    demo_dishwasher_tab_raw.main()
