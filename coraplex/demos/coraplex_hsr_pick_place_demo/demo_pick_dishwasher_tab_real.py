"""
A dry run of picking up a dishwasher tab: the HSR, standing before the coffee table,
takes a tab that exists only in the world model from the table corner nearest to it,
and lifts it. It does not drive to the table and perceives nothing.

Run it from this folder. On the real HSR, Giskard has to be running, started with this
folder and ``../suturo_pick_and_place_challenge`` on its ``PYTHONPATH``::

    python demo_pick_dishwasher_tab_real.py
    python demo_pick_dishwasher_tab_real.py --execution mujoco [--headless]
    python demo_pick_dishwasher_tab_real.py --execution kinematic

The first runs on the real robot, the others on the simulated one, with or without the
physics of MuJoCo.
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

# Imported first: it hides the old robokudo of ~/robokudo_ws from all later imports.
from demo_perceive_grasp_object_available import BaseHoldingPickUpAction

import argparse
from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

import numpy as np
from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
)
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix, Pose2D
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.predefined_maps.kitchen_environment import (
    KitchenEnvironment,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
)
from semantic_digital_twin.specifications.connections import (
    Connection6DoFSpecification,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.world_entity import Body
from semantic_digital_twin.world_description.contact import ContactParameters

from demo_initialize import DemoResourceFile, ExecutionMode
from demo_perceive_poses import PosePerceivingDemonstration
from demo_pick_and_place_m1 import (
    PickAndPlaceDemonstration,
    SpotOnSurface,
    SurveyedArea,
)

# The simulated tab demo imports its sibling as ``demo``.
sys.path.append(str(Path(__file__).resolve().parents[1] / "coraplex_hsr_mujoco_demo"))

from demo_dishwasher_tab import (  # noqa: E402
    DishwasherTabTransportDemonstration,
)

# %% the bodies


class DryRunBody(StrEnum):
    """
    The names of the bodies the dry run works with.
    """

    DISHWASHER_TAB = "dishwasher_tab"
    COFFEE_TABLE = "coffee_table"


# %% the demonstration


@dataclass(kw_only=True)
class DishwasherTabDryRunDemonstration(PosePerceivingDemonstration):
    """
    The HSR takes the tab from above off the coffee table corner nearest to it, as the
    simulated tab demo grasps it, and lifts it.
    """

    ros_node_name: str = "hsr_pick_dishwasher_tab_demo"
    """
    Name of the node this demonstration registers.
    """

    collision_avoidance: bool = True
    """
    Whether collision avoidance is added to every motion state chart of this run.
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

    fingertip_offset: float = 0.029
    """
    How far the grasp is pulled back along its approach, in meters, so that the
    fingertips rather than the palm reach the tab.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(
            x=3.7, y=2.5
        )
    )
    """
    Where the simulated HSR stands, before the coffee table and facing it; the real
    robot stays where it is.
    """

    grip_contact_time_constant: timedelta = timedelta(milliseconds=4)
    """
    How long a contact of the tab or a fingertip takes to resolve a penetration in
    simulation; shorter keeps the fingers further out of the tab.
    """

    fingertip_friction: float = 1.0
    """
    The sliding friction of the fingertips in simulation.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def start_simulation(self, world: World) -> None:
        """
        In a simulated run, lays the tab on the coffee table, lets the robot touch it
        and stiffens the contacts of the grasp first, so the physics starts with all
        three, then does what :meth:`RobotDemonstration.start_simulation` does.
        """
        if self.runs_in_simulation:
            tab = self.lay_tab_on_table(world=world)
            self.allow_touching(world=world, bodies=tab.bodies_with_collision)
            self.stiffen_grasp_contacts(tab=tab)
        super().start_simulation(world)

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

    def stiffen_grasp_contacts(self, *, tab: DishwasherTab) -> None:
        """
        :param tab: The tab, which gets the contacts a gripper holds it by, as do the
            robot's fingertips, since physics blends the two sides of a contact.
        """
        ContactParameters.create_for_grasped_object(
            resolution_time_constant=self.grip_contact_time_constant
        ).apply_to(tab.bodies_with_collision)
        [robot] = tab.root._world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        ContactParameters.create_for_grasped_object(
            sliding_friction=self.fingertip_friction,
            resolution_time_constant=self.grip_contact_time_constant,
        ).apply_to([finger.tip for finger in arm.end_effector.fingers])

    def find_dining_table_area(self, *, world: World) -> SurveyedArea:
        """
        Unlike :meth:`PickAndPlaceDemonstration.find_dining_table_area`, gives the space
        above the coffee table, so the robot looks there.
        """
        coffee_table = world.get_semantic_annotation_by_name(
            DryRunBody.COFFEE_TABLE.value
        )
        return SurveyedArea.from_surface(
            surface=coffee_table.root, height=self.table_survey_height
        )

    def perform_plan(self, world: World) -> None:
        """
        Lays the tab on the coffee table, looks at the table as
        :meth:`RobotDemonstration.perform_plan` does, then picks the tab up, without
        moving to another standing pose.
        """
        tab = self.lay_tab_on_table(world=world)
        super(PickAndPlaceDemonstration, self).perform_plan(world)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        grasp = DishwasherTabTransportDemonstration(
            gripper_clearance=self.gripper_clearance
        )._compute_grasp(
            standing_pose=Pose2D.from_pose(robot.root.global_pose), graspable=tab
        )
        grasp = GraspCandidate(
            graspable=tab,
            grasp_pose=(
                grasp.grasp_pose.homogeneous_matrix
                @ HomogeneousTransformationMatrix.from_xyz_rpy(
                    x=-self.fingertip_offset
                )
            ).pose,
        )
        pick_up = BaseHoldingPickUpAction(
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
        self.execute_steps(
            world=world,
            steps=[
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
            ],
        )

    def lay_tab_on_table(self, *, world: World) -> DishwasherTab:
        """
        :param world: The world the plan is performed in.
        :return: The tab, lying :attr:`corner_inset` inside the corner of the coffee
            table nearest to the robot; a tab left by an earlier run is moved there.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        table = world.get_semantic_annotation_by_name(
            DryRunBody.COFFEE_TABLE.value
        ).root
        table_box = table.collision.as_bounding_box_collection_in_frame(
            table
        ).bounding_box()
        robot_position = world.transform(robot.root.global_pose, table).position.to_np()
        spot = SpotOnSurface(
            x=float(np.sign(robot_position[0]) * (table_box.max_x - self.corner_inset)),
            y=float(np.sign(robot_position[1]) * (table_box.max_y - self.corner_inset)),
        )
        name = DryRunBody.DISHWASHER_TAB.value
        if not world.is_kinematic_structure_entity_in_world_by_name(name):
            return spot.spawn_object(
                specification=DishwasherTab.get_annotation_specification(
                    name=name,
                    root_specification=BodySpecification.mesh(
                        name,
                        str(DemoResourceFile.DISHWASHER_TAB),
                        connection_specification=Connection6DoFSpecification(),
                    ),
                ),
                surface=table,
            )
        tab = world.get_semantic_annotation_by_name(name)
        # A tab an earlier run picked up still hangs from the hand, where Giskard
        # counts it as part of the robot and aborts on it touching the table.
        with world.modify_world():
            world.move_branch(tab.root, world.root)
        tab.root.parent_connection.origin = world.transform(
            spot.compute_resting_pose(surface=table, body=tab.root), world.root
        ).homogeneous_matrix
        return tab


# %% running the demonstration


def main(
    execution: ExecutionMode = ExecutionMode.REAL_ROBOT,
    collision_avoidance: bool = True,
    headless: bool = False,
    fingertip_offset: float = DishwasherTabDryRunDemonstration.fingertip_offset,
) -> World:
    """
    Run the demonstration.

    :param execution: What performs the plan: the real robot or one of the simulations.
    :param collision_avoidance: Whether the statechart avoids collisions.
    :param headless: Whether the physics runs without a viewer.
    :param fingertip_offset: How far the grasp is pulled back along its approach, in
        meters.
    :return: The world the HSR picked up the tab in.
    """
    return DishwasherTabDryRunDemonstration(
        executor_type=execution.executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
        fingertip_offset=fingertip_offset,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_real

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--execution",
        type=ExecutionMode,
        choices=list(ExecutionMode),
        default=ExecutionMode.REAL_ROBOT,
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--fingertip-offset",
        type=float,
        default=DishwasherTabDryRunDemonstration.fingertip_offset,
    )
    parser.add_argument(
        "--no-collision-avoidance", dest="collision_avoidance", action="store_false"
    )
    demo_pick_dishwasher_tab_real.main(**vars(parser.parse_args()))
