"""
The HSR picks up the first object it sees on the dining table, drives in front of the
cupboard and sets the object down at a fixed spot on its second shelf layer from the
bottom.

Run it from this folder, on the real HSR with Giskard and RoboKudo running and Giskard
started with this folder and the robokudo filter on its ``PYTHONPATH``::

    python demo_pick_and_place_in_shelf_better.py
"""

from __future__ import annotations

# %% imports

# Imported first: it hides the old robokudo of ~/robokudo_ws from all later imports.
from demo_perceive_grasp_object_available import BaseHoldingPickUpAction

from dataclasses import dataclass, field
from enum import StrEnum

import numpy as np

from coraplex.plans.executors import PlanExecutor, PhysicallySimulatedPlanExecutor
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Parallel, Sequence
from cramph.node import StatechartNode
from giskardpy.motion_statechart.tasks.collision_avoidance import (
    UpdateTemporaryCollisionRules,
)
from krrood_spatial_math.spatial_types import Pose, Pose2D
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.predefined_maps.kitchen_environment_new import (
    LocalizationMapKitchenEnvironment,
)
from semantic_digital_twin.robots.robot_parts import Arm
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world import World

from demo_perceive_grasp_and_place_back import PlacingBackDemonstration
from demo_pick_and_place_m1 import (
    GraspApproach,
    LayerFront,
    SceneBody,
    ShelfLayerView,
    SpotOnSurface,
)
from hsr_gripper import HsrRealRobotPlanExecutor
from speech.say_action import SayAction

# %% what the robot says


class ShelvingAnnouncement(StrEnum):
    """
    What the HSR says right before it sets the object it holds down in the cupboard, with
    ``{object_name}`` filled in with the spoken name of the object.
    """

    PUTTING_IN_SHELF = "I will put the {object_name} in the shelf."
    """
    Before the HSR sets the object down on the shelf layer.
    """

    def about(self, *, object_name: str) -> str:
        """
        :param object_name: The spoken name of the object the robot puts away.
        :return: The announcement about ``object_name``.
        """
        return self.format(object_name=object_name)


# %% the demonstration


@dataclass(kw_only=True)
class PlacingInShelfDemonstration(PlacingBackDemonstration):
    """
    The HSR picks up the first object it sees on the dining table and puts it at
    :attr:`shelf_spot` on the shelf layer :attr:`shelf_layer_index` of the cupboard.
    """

    ros_node_name: str = "hsr_pick_and_place_in_shelf_demo"
    """
    Name of the node this demonstration registers.
    """

    shelf_layer_views: list[ShelfLayerView] = field(
        default_factory=lambda: [
            ShelfLayerView(height=0.098, torso_state=TorsoState.LOW),
            ShelfLayerView(height=0.541, torso_state=TorsoState.LOW),
            ShelfLayerView(height=1.053, torso_state=TorsoState.MID),
            ShelfLayerView(height=1.487, torso_state=TorsoState.HIGH),
        ]
    )
    """
    The shelf layers of the cupboard of the localization map kitchen, from the lowest up.
    """

    shelf_layer_index: int = 1
    """
    Which shelf layer the object is put on, counted from 0 at the bottom.
    """

    shelf_spot: SpotOnSurface = field(
        default_factory=lambda: SpotOnSurface(x=-0.08, y=0.0)
    )
    """
    Where on the shelf layer the object is put, in the layer's frame, whose x axis points
    into the cupboard.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=LocalizationMapKitchenEnvironment())

    def create_taking_steps(
        self,
        *,
        standing_pose: Pose2D,
        backing_away_pose: Pose2D,
        grasp: GraspCandidate,
        arm: Arm,
        object_name: str,
    ) -> list[StatechartNode]:
        """
        Unlike :meth:`PlacingBackDemonstration.create_taking_steps`, carries the object
        to the cupboard after the pick-up and sets it down at :attr:`shelf_spot`.

        From the pick-up until the object is set down, the robot may touch the object.
        """
        graspable = grasp.graspable
        world = graspable.root._world
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        taking_steps = super(PlacingBackDemonstration, self).create_taking_steps(
            standing_pose=standing_pose,
            backing_away_pose=backing_away_pose,
            grasp=grasp,
            arm=arm,
            object_name=object_name,
        )
        [pick_up_index] = [
            index
            for index, step in enumerate(taking_steps)
            if isinstance(step, BaseHoldingPickUpAction)
        ]
        taking_steps.insert(pick_up_index, MoveTorsoAction(torso_state=TorsoState.HIGH))
        pick_up_end = pick_up_index + 2

        layer = self.find_shelf_layers(world=world)[self.shelf_layer_index]
        front = LayerFront(
            layer=layer,
            cabinet=world.get_semantic_annotation_by_name(SceneBody.CUPBOARD),
        )
        lining_up_pose = front.compute_standing_pose(
            distance=self.shelf_lining_up_distance
        )
        holding_steps = [
            *taking_steps[pick_up_end:],
            NavigateAction(planar_goal_pose=lining_up_pose),
            NavigateAction(
                planar_goal_pose=front.compute_standing_pose(
                    distance=self.shelf_standing_distance
                )
            ),
            SayAction(
                sentence=ShelvingAnnouncement.PUTTING_IN_SHELF.about(
                    object_name=object_name
                )
            ),
            PlaceAction(
                arm=arm,
                graspable=graspable,
                goal_pose=self.compute_shelf_pose(grasp=grasp, front=front),
            ),
        ]
        return [
            *taking_steps[:pick_up_end],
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

    def compute_shelf_pose(self, *, grasp: GraspCandidate, front: LayerFront) -> Pose:
        """
        :param grasp: The grasp the object is held by.
        :param front: The front of the layer the object is put on.
        :return: The pose of the object standing at :attr:`shelf_spot`, in the world
            frame, turned so that the hand holding it points into the cupboard.
        """
        layer_body = front.layer.root
        world = layer_body._world
        inward_x, inward_y = front.inward_direction
        spot = SpotOnSurface(
            x=self.shelf_spot.x,
            y=self.shelf_spot.y,
            yaw=GraspApproach(grasp=grasp).compute_object_yaw(
                approach_yaw=float(np.arctan2(inward_y, inward_x))
            ),
        )
        return world.transform(
            spot.compute_resting_pose(surface=layer_body, body=grasp.graspable.root),
            world.root,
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
    :return: The world the HSR put the object into the cupboard in.
    """
    return PlacingInShelfDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_pick_and_place_in_shelf_better

    demo_pick_and_place_in_shelf_better.main()
