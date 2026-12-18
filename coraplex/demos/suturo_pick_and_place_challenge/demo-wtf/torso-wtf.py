"""
The HSR parks its arm and moves its torso up and down in the kitchen environment, in
MuJoCo.

Run it from this folder::

    python torso-wtf.py
"""

from __future__ import annotations

from dataclasses import dataclass, field

from typing_extensions import TYPE_CHECKING

from coraplex.demonstrations import RobotDemonstration
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import (
    PhysicallySimulatedPlanExecutor,
    RealRobotPlanExecutor,
)
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction, ParkArmsAction
from cramph.composites import Sequence
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from cramph.context import ContextExtension, StatechartContext
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class TorsoHighLowDemonstration(RobotDemonstration):
    """
    The HSR parks its arm, then raises its torso high and lowers it again, once per
    cycle.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot whose torso moves.
    """

    ros_node_name: str = "hsr_torso_high_low_demo"
    """
    Name of the node this demonstration registers.
    """

    executor_type: type[PlanExecutor] = RealRobotPlanExecutor
    """
    The executor running the plan, which performs it in MuJoCo.
    """

    robot_start: HomogeneousTransformationMatrix = field(
        default_factory=lambda: HomogeneousTransformationMatrix.from_xyz_rpy(x=0, y=0)
    )
    """
    Where the HSR stands while its torso moves.
    """

    number_of_cycles: int = 2
    """
    How often the torso goes high and back low.
    """

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start,
        )

    def is_scene_populated(self, world: World) -> bool:
        return bool(world.get_semantic_annotations_by_type(Floor))

    def build_context_extensions(self, world: World) -> list[ContextExtension]:
        return [
            RobotAccess(
                robot=world.get_semantic_annotations_by_type(self.used_robot)[0]
            )
        ]

    def build_statechart(self, context: StatechartContext) -> Statechart:
        robot = context.require_extension(extension_type=RobotAccess).robot
        torso_moves = [
            MoveTorsoAction(torso_state=torso_state, threshold=0.05)
            for _ in range(self.number_of_cycles)
            for torso_state in (TorsoState.HIGH, TorsoState.LOW)
        ]
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    MoveTorsoAction(torso_state=TorsoState.HIGH),
                    MoveTorsoAction(torso_state=TorsoState.LOW),
                    # *torso_moves,
                ]
            )
        )
        return statechart


# %% running the demonstration


def main(
    executor_type: type[PlanExecutor] = RealRobotPlanExecutor,
    headless: bool = False,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :param headless: Whether the physics runs without a viewer.
    :return: The world the HSR moved its torso in.
    """
    return TorsoHighLowDemonstration(
        executor_type=executor_type, headless=headless
    ).run()


if __name__ == "__main__":
    main()
