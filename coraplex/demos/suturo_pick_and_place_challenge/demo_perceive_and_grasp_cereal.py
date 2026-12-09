"""
The HSR looks at the dining table from where it stands, finds the cereal through its
perception and picks it up. Only the perceiving and grasping part of
:mod:`demo_pick_and_place_m1`, without driving to the table, the shelf or the trash can.

Run it from this folder, on the real HSR with Giskard and RoboKudo running and Giskard
started with this folder on its ``PYTHONPATH``::

    python demo_perceive_and_grasp_cereal.py
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from demo_perceive_poses import TableViewingDemonstration
from demo_pick_and_place_m1 import (
    ObjectSurvey,
    PickAndPlaceDemonstration,
    SceneBody,
    SeenObject,
)
from exceptions import ObjectToShelveNotSeen
from hsr_gripper import HsrRealRobotPlanExecutor

if TYPE_CHECKING:
    from coraplex.plans.executors import PlanExecutor
    from semantic_digital_twin.world import World

# %% the demonstration


@dataclass(kw_only=True)
class CerealGraspingDemonstration(TableViewingDemonstration):
    """
    The HSR looks at the dining table as :class:`TableViewingDemonstration` does,
    finds the cereal among what it sees there and picks it up as
    :class:`PickAndPlaceDemonstration` does.
    """

    ros_node_name: str = "hsr_perceive_and_grasp_cereal_demo"
    """
    Name of the node this demonstration registers.
    """

    def perform_plan(self, world: World) -> None:
        """
        Looks at the dining table as :meth:`RobotDemonstration.perform_plan` does, then
        finds the cereal there, puts it where it is seen and picks it up.
        """
        super(PickAndPlaceDemonstration, self).perform_plan(world)
        survey = self.create_object_survey(world=world)
        seen_cereal = self.find_cereal(survey=survey, world=world)
        cereal = world.get_semantic_annotation_by_name(SceneBody.CEREAL)
        survey.record_sighting(seen_object=seen_cereal, world_object=cereal)
        self.take_table_object(
            world=world,
            table_object=cereal,
            object_name=seen_cereal.spoken_class_name,
        )

    def find_cereal(self, *, survey: ObjectSurvey, world: World) -> SeenObject:
        """
        :param survey: What the robot sees through.
        :param world: The world the plan is performed in, the robot looking at the
            table.
        :return: The first object of :attr:`shelved_category` the robot sees on the
            dining table.
        :raises ObjectToShelveNotSeen: If the robot sees no such object there.
        """
        seen_objects = survey.survey_objects(
            area=self.find_dining_table_area(world=world)
        )
        for seen_object in seen_objects:
            if issubclass(seen_object.category, self.shelved_category):
                return seen_object
        raise ObjectToShelveNotSeen(
            shelved_category=self.shelved_category,
            seen_class_names=[seen_object.class_name for seen_object in seen_objects],
        )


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
    :return: The world the HSR picked up the cereal in.
    """
    return CerealGraspingDemonstration(
        executor_type=executor_type,
        collision_avoidance=collision_avoidance,
        headless=headless,
    ).run()


if __name__ == "__main__":
    # Giskard rebuilds the plan from class paths and cannot import "__main__".
    import demo_perceive_and_grasp_cereal

    demo_perceive_and_grasp_cereal.main()
