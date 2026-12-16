"""
Checks the milestone 1 pick-up from a table and place on a shelf with the fanta as a
can: the HSR only puts it from the dining table next to the cola in the cupboard, or
carries out the whole plan with ``--whole-plan``. ``--kinematic`` runs without physics
in RViz instead of MuJoCo::

    python demo_pick_up_and_shelve.py
    python demo_pick_up_and_shelve.py --whole-plan
    python demo_pick_up_and_shelve.py --kinematic
"""

from __future__ import annotations

from argparse import ArgumentParser
from dataclasses import dataclass, replace
from datetime import timedelta

from coraplex.plans.executors import (
    KinematicallySimulatedPlanExecutor,
    PhysicallySimulatedPlanExecutor,
)
from krrood.patterns.called_positionally import called_positionally
from semantic_digital_twin.world_description.contact import ContactParameters
from typing_extensions import TYPE_CHECKING

from m1.demonstration import ObjectTransport, PickAndPlaceDemonstration
from m1.scene import CanPlacement, ChallengeObject, KitchenFurniture, KitchenScene
from m1.stations import Station

if TYPE_CHECKING:
    from semantic_digital_twin.world import World

# %% the kitchen of the check


def create_scene_with_fanta_can(
    *, diameter: float = 0.075, height: float = 0.115, depth_on_table: float = 0.25
) -> KitchenScene:
    """
    :param diameter: The diameter of the can, in meters; that of the chips can.
    :param height: The height of the can, in meters; half that of the chips can.
    :param depth_on_table: Where the objects on the dining table stand along its x axis,
        towards the edge the robot takes them from, in meters.
    :return: The challenge's kitchen, with the objects on the dining table moved to
        :paramref:`depth_on_table` and the fanta a can in place of the bottle mesh.
    """
    scene = KitchenScene.create_challenge_setup()
    table_objects = scene.table_objects[KitchenFurniture.DINING_TABLE]
    table_objects[:] = [
        replace(placement, spot=replace(placement.spot, x=depth_on_table))
        for placement in table_objects
    ]
    [fanta_index] = [
        index
        for index, placement in enumerate(table_objects)
        if placement.body_name is ChallengeObject.FANTA
    ]
    bottle = table_objects[fanta_index]
    table_objects[fanta_index] = CanPlacement(
        annotation_type=bottle.annotation_type,
        body_name=bottle.body_name,
        diameter=diameter,
        height=height,
        spot=bottle.spot,
    )
    return scene


# %% the demonstration of the check


@dataclass(kw_only=True)
class StiffGripDemonstration(PickAndPlaceDemonstration):
    """
    A :class:`PickAndPlaceDemonstration` whose fanta and fingertips have stiffer and,
    for the fingertips, more gripping contacts, as the dishwasher tab demonstration
    gave them.
    """

    grip_contact_time_constant: timedelta = timedelta(milliseconds=4)
    """
    How long a contact of the fanta or a fingertip takes to resolve a penetration in
    simulation; shorter keeps the fingers further out of the fanta.
    """

    fingertip_friction: float = 1.0
    """
    The sliding friction coefficient of the simulated fingertips.
    """

    @called_positionally
    def start_simulation(self, world: World) -> None:
        """
        Stiffens the contacts of the grasp first, so the physics starts with them, then
        does what :meth:`PickAndPlaceDemonstration.start_simulation` does.
        """
        fanta = world.get_semantic_annotation_by_name(ChallengeObject.FANTA)
        ContactParameters.create_for_grasped_object(
            resolution_time_constant=self.grip_contact_time_constant
        ).apply_to(fanta.bodies_with_collision)
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        [arm] = robot.all_arms
        ContactParameters.create_for_grasped_object(
            sliding_friction=self.fingertip_friction,
            resolution_time_constant=self.grip_contact_time_constant,
        ).apply_to([finger.tip for finger in arm.end_effector.fingers])
        super().start_simulation(world)


# %% running the check


def main() -> World:
    """
    Run the check as the command line says.

    :return: The world the HSR put the fanta into the cupboard in.
    """
    parser = ArgumentParser(
        description="Pick the fanta up from the dining table and put it on a shelf."
    )
    parser.add_argument(
        "--kinematic", action="store_true", help="run without physics, shown in RViz"
    )
    parser.add_argument(
        "--whole-plan",
        action="store_true",
        help="carry out every transport and the dishwasher tab, not only the fanta",
    )
    arguments = parser.parse_args()
    fanta_only = (
        {}
        if arguments.whole_plan
        else dict(
            transports=[
                ObjectTransport(
                    transported_object=ChallengeObject.FANTA,
                    source=Station.DINING_TABLE,
                    destination=Station.CUPBOARD,
                    neighbour=ChallengeObject.COLA,
                )
            ],
            fetches_dishwasher_tab=False,
        )
    )
    return StiffGripDemonstration(
        executor_type=(
            KinematicallySimulatedPlanExecutor
            if arguments.kinematic
            else PhysicallySimulatedPlanExecutor
        ),
        scene=create_scene_with_fanta_can(),
        scene_joints_movable=False,
        **fanta_only,
    ).run()


if __name__ == "__main__":
    main()
