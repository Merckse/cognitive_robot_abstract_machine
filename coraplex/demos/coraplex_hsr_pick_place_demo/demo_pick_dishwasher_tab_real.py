"""
A dry run of picking up a dishwasher tab: the HSR, standing before the coffee table,
takes a tab that exists only in the world model from the table corner nearest to it,
puts it back and parks its arm. It does not drive to the table and perceives nothing.

Run it from this folder, on the real HSR with Giskard running and Giskard started with
this folder and ``../suturo_pick_and_place_challenge`` on its ``PYTHONPATH``::

    python demo_pick_dishwasher_tab_real.py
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

from dataclasses import dataclass
from enum import StrEnum

import numpy as np
from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.plans.executors import PlanExecutor
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
    ParkArmsAction,
)
from krrood_spatial_math.spatial_types import Pose2D
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment_new import (
    LocalizationMapKitchenEnvironment,
)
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

from demo_initialize import DemoResourceFile
from demo_perceive_poses import PosePerceivingDemonstration
from demo_pick_and_place_m1 import (
    PickAndPlaceDemonstration,
    SpotOnSurface,
    SurveyedArea,
)
from hsr_gripper import HsrRealRobotPlanExecutor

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
    simulated tab demo grasps it, and puts it back.
    """

    ros_node_name: str = "hsr_pick_dishwasher_tab_demo"
    """
    Name of the node this demonstration registers.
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

    gripper_clearance: float = 0.02
    """
    How far above the table the closed gripper stays at the grasp, in meters.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=LocalizationMapKitchenEnvironment())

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
        Looks at the coffee table as :meth:`RobotDemonstration.perform_plan` does, then
        lays the tab on it, picks it up, puts it back and parks the arm, without moving
        to another standing pose.
        """
        super(PickAndPlaceDemonstration, self).perform_plan(world)
        tab = self.lay_tab_on_table(world=world)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        grasp = DishwasherTabTransportDemonstration(
            gripper_clearance=self.gripper_clearance
        )._compute_grasp(
            standing_pose=Pose2D.from_pose(robot.root.global_pose), graspable=tab
        )
        tab_pose = tab.root.global_pose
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
                PlaceAction(arm=arm, graspable=tab, goal_pose=tab_pose),
                ParkArmsAction(arms=[arm]),
                MoveTorsoAction(torso_state=TorsoState.LOW),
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
        tab.root.parent_connection.origin = world.transform(
            spot.compute_resting_pose(surface=table, body=tab.root), world.root
        ).homogeneous_matrix
        return tab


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
    :return: The world the HSR picked up the tab in.
    """
    return DishwasherTabDryRunDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_real

    demo_pick_dishwasher_tab_real.main()
