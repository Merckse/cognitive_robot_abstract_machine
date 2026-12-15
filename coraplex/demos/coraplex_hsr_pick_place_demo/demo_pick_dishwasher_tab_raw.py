"""
The HSR, standing before the coffee table, takes a tab that exists only in the world
model from the table corner nearest to it and parks its arm with it. It neither drives
nor perceives.

Run it from this folder, in MuJoCo, without physics or on the real HSR::

    python demo_pick_dishwasher_tab_raw.py --execution mujoco
    python demo_pick_dishwasher_tab_raw.py --execution kinematic
    python demo_pick_dishwasher_tab_raw.py --execution real --talking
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

from dataclasses import dataclass, field
from datetime import timedelta
from enum import StrEnum

import numpy as np

from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix,
    Pose,
    Pose2D,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    DishwasherTab,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.world_entity import Body

from demo_initialize import (
    BaseHoldingPickUpAction,
    DemoResourceFile,
    ExecutionMode,
    RawDemonstration,
    RunParameters,
    SpotOnSurface,
)
from exceptions import PerceptionNotSupported

# The simulated tab demo imports its sibling as ``demo``.
sys.path.append(str(Path(__file__).resolve().parents[1] / "coraplex_hsr_mujoco_demo"))

from demo_dishwasher_tab import (  # noqa: E402
    DishwasherTabTransportDemonstration,
)

# %% the bodies


class RawDemoBody(StrEnum):
    """
    The names of the bodies the demonstration works with.
    """

    DISHWASHER_TAB = "dishwasher_tab"
    COFFEE_TABLE = "coffee_table"


class TabAnnouncement(StrEnum):
    """
    What the HSR says about the dishwasher tab.
    """

    PICKING_UP = "I will pick up the dishwasher tab."


# %% the demonstration


@dataclass(kw_only=True)
class DishwasherTabRawDemonstration(
    RawDemonstration, DishwasherTabTransportDemonstration
):
    """
    The HSR takes the tab from above off the coffee table corner nearest to it, grasping
    it as :class:`DishwasherTabTransportDemonstration` does.
    """

    ros_node_name: str = "hsr_dishwasher_tab_raw_demo"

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

    grip_contact_time_constant: timedelta = timedelta(milliseconds=4)
    """
    How long a contact of the tab or a fingertip takes to resolve a penetration in
    simulation; shorter keeps the fingers further out of the tab.
    """

    fingertip_friction: float = 1.0
    """
    The sliding friction coefficient of the simulated fingertips.
    """

    def is_scene_populated(self, world: World) -> bool:
        return world.is_kinematic_structure_entity_in_world_by_name(
            RawDemoBody.COFFEE_TABLE.value
        )

    def populate_scene(self, world: World) -> None:
        """
        Adds nothing: the tab is laid on the table once the robot's position is known,
        see :meth:`start_simulation`.
        """

    def start_simulation(self, world: World) -> None:
        """
        Lays the tab on the coffee table and stiffens the contacts of the grasp first,
        so the physics starts with both, then does what
        :meth:`RobotDemonstration.start_simulation` does.
        """
        if self.perception:
            raise PerceptionNotSupported(demonstration_type=type(self))
        tab = self.lay_tab_on_table(world=world)
        self.stiffen_grasp_contacts(tab=tab)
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
                    *self.create_saying_steps(
                        sentence=TabAnnouncement.PICKING_UP.value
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
            tab = self.spawn_graspable(
                world=world,
                annotation_type=DishwasherTab,
                name=name,
                mesh_file=DemoResourceFile.DISHWASHER_TAB,
            )
            # Also while the fingers hold it.
            self.allow_touching(world=world, bodies=tab.bodies_with_collision)
        tab.root.parent_connection.origin = world.transform(
            self.compute_corner_pose(table=table, tab=tab), world.root
        ).homogeneous_matrix
        return tab

    def stiffen_grasp_contacts(self, *, tab: DishwasherTab) -> None:
        """
        :param tab: The tab, which gets the contacts a gripper holds it by, as do the
            robot's fingertips, since physics blends the two sides of a contact.
        """
        ContactParameters.create_for_grasped_object(
            resolution_time_constant=self.grip_contact_time_constant
        ).apply_to(tab.bodies_with_collision)
        world = tab.root._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        ContactParameters.create_for_grasped_object(
            sliding_friction=self.fingertip_friction,
            resolution_time_constant=self.grip_contact_time_constant,
        ).apply_to([finger.tip for finger in arm.end_effector.fingers])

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
        robot_position = world.transform(robot.root.global_pose, table).position.to_np()
        spot = SpotOnSurface(
            x=float(np.sign(robot_position[0]) * (table_box.max_x - self.corner_inset)),
            y=float(np.sign(robot_position[1]) * (table_box.max_y - self.corner_inset)),
        )
        return spot.compute_resting_pose(surface=table, body=tab.root)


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
    :param perception: Not supported by this demonstration.
    :param headless: Whether MuJoCo runs without a window.
    :param collision_avoidance: Whether the motions avoid collisions.
    :param scene_joints_movable: Whether the furniture's joints can move.
    :return: The world the HSR picked up the tab in.
    """
    parameters = RunParameters(
        execution=execution,
        talking=talking,
        perception=perception,
        headless=headless,
        collision_avoidance=collision_avoidance,
        scene_joints_movable=scene_joints_movable,
    )
    return DishwasherTabRawDemonstration.from_parameters(parameters=parameters).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_dishwasher_tab_raw

    demo_pick_dishwasher_tab_raw.main(**vars(RunParameters.from_command_line()))
