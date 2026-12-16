"""
The errors of the pick-and-place demonstration of milestone 1.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from semantic_digital_twin.semantic_annotations.mixins import (
        HasRootBody,
        IsGraspable,
    )

# %% handling objects


@dataclass
class ObjectNotPickedUp(DataclassException):
    """
    The robot was to set down an object it never picked up.
    """

    held_object: IsGraspable
    """
    The object the robot was to set down.
    """

    def error_message(self) -> str:
        return f"The robot never picked up {self.held_object.name}, so it cannot set it down."

    def suggest_correction(self) -> str:
        return "Pick the object up with the same manipulation before placing it."


@dataclass
class NoFreeTableSpot(DataclassException):
    """
    Every point of a table where an object could be set down is taken by other objects.
    """

    table: HasRootBody
    """
    The table the object was to be set down on.
    """

    def error_message(self) -> str:
        return f"No spot on {self.table.name} is free to set an object down on."

    def suggest_correction(self) -> str:
        return "Clear the table, or lower the clearance kept from the objects standing on it."


@dataclass
class NoGraspFitsHand(DataclassException):
    """
    Every grasp an object offers is wider across the fingers than the hand opens.
    """

    picked_object: IsGraspable
    """
    The object the robot was to pick up.
    """

    widest_fitting_width: float
    """
    The widest an object may be across the fingers to be grasped, in meters.
    """

    def error_message(self) -> str:
        return (
            f"No grasp of {self.picked_object.name} is at most "
            f"{self.widest_fitting_width:.3f} m wide across the fingers."
        )

    def suggest_correction(self) -> str:
        return "Turn the object so a narrow side faces the robot, or use a wider hand."
