"""
The actions that open a dishwasher, whose door folds down towards the robot.

Ported from the goals ``MoveAroundHinge``, ``AlignToPushDoor`` and ``PrePushDoor`` of
https://github.com/MideCry/giskardpy/tree/bachelor_thesis and their sequence
``hsrb_dishwasher_test`` of https://github.com/MideCry/giskardpy_ros.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from typing_extensions import TYPE_CHECKING

from coraplex.datastructures.trajectory import PoseTrajectory
from coraplex.robot_plans.actions.base import SequentialAction
from coraplex.robot_plans.actions.core.container import MovesContainerByItsHandle
from coraplex.robot_plans.actions.core.robot_body import (
    FollowToolCenterPointPathAction,
    SetGripperAction,
)
from coraplex.robot_plans.mixins import (
    HasArmParameter,
    HasGraspCandidateParameter,
    MovesToolCenterPoint,
)
from giskardpy.motion_statechart.tasks.grasped_mechanism import (
    ArticulateGraspedMechanism,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Pose3Dimensional,
    RotationMatrix,
    Vector3Dimensional,
)
from semantic_digital_twin.collision_checking.collision_matrix import CollisionRule
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
    AllowCollisionForBodies,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.semantic_annotations.semantic_annotations import Handle
from semantic_digital_twin.world_description.connections import ScrewAxisConnection

if TYPE_CHECKING:
    from cramph.node import StatechartNode
    from giskardpy.motion_statechart.graph_node import MotionStatechartNode
    from semantic_digital_twin.world_description.world_entity import Body

# %% where the hand is around a hinged door


@dataclass(kw_only=True)
class HandSpotAroundHinge:
    """
    Where a hand is beside a hinged door, its fingers closing along the hinge.
    """

    handle_distance_factor: float
    """
    How far the hand is from the hinge, as a multiple of the distance of the handle.
    """

    closing_angle: float = 0.0
    """
    How far the hand is turned about the hinge from the door to where the door closes,
    in radians; negative on the side of the handle.
    """

    inward_tilt: float = 0.0
    """
    How far the hand is turned from pointing at the hinge to pointing where the door
    closes, in radians.
    """

    height: float = 0.0
    """
    How far the hand is shifted off the hinge to where the door closes, in meters.
    """


@dataclass(kw_only=True)
class DoorSwing:
    """
    The plane the handle of a hinged door swings in.
    """

    handle: Handle
    """
    The handle of the door.
    """

    @property
    def hinge(self) -> ScrewAxisConnection:
        """
        The connection the door swings about.
        """
        return self.handle.root.get_first_parent_connection_of_type(
            connection_type=ScrewAxisConnection
        )

    @property
    def door(self) -> Body:
        """
        The body that swings about the hinge.
        """
        return self.hinge.child

    @property
    def door_P_handle(self) -> np.ndarray:
        """
        The homogeneous position of the handle in the frame of the door.
        """
        return self.door._world.compute_forward_kinematics_np(
            root=self.door, tip=self.handle.root
        )[:, 3]

    @property
    def door_T_swing(self) -> HomogeneousTransformationMatrix3Dimensional:
        """
        The frame on the hinge, relative to the door, whose x axis points along the door
        to its handle, whose y axis is the axis the door opens about and whose z axis
        points where the door closes.
        """
        hinge_T_door = self.hinge.connection_T_child_expression.to_np()
        hinge_V_handle = Vector3Dimensional.from_iterable(
            data=(hinge_T_door @ self.door_P_handle)[:3]
        )
        opening_axis = self.hinge.screw_axis.unit_direction
        along_door = opening_axis.cross(other=hinge_V_handle).cross(other=opening_axis)
        along_door.scale(a=1)
        hinge_R_swing = RotationMatrix.from_vectors(x=along_door, y=opening_axis)
        return HomogeneousTransformationMatrix3Dimensional(
            data=np.linalg.inv(hinge_T_door) @ hinge_R_swing.to_np(),
            reference_frame=self.door,
        )

    @property
    def handle_distance(self) -> float:
        """
        How far the handle is from the hinge along the door, in meters.
        """
        swing_T_door = np.linalg.inv(self.door_T_swing.to_np())
        return float((swing_T_door @ self.door_P_handle)[0])

    @property
    def inner_side_height(self) -> float:
        """
        How far the inner side of the door lies off the hinge, in meters.
        """
        swing_T_door = np.linalg.inv(self.door_T_swing.to_np())
        vertices = self.door.combined_mesh.vertices
        return float(np.max(vertices @ swing_T_door[2, :3]) + swing_T_door[2, 3])

    def compute_hand_pose(self, *, spot: HandSpotAroundHinge) -> Pose3Dimensional:
        """
        :param spot: Where the hand is.
        :return: The grasp frame of the hand there, relative to the door. Of the two
            ways the fingers close along the hinge it is the one an HSR before the door
            reaches without turning its arm over.
        """
        return (
            self.door_T_swing
            @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                pitch=-spot.closing_angle
            )
            @ HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=spot.handle_distance_factor * self.handle_distance,
                z=spot.height,
                roll=np.pi,
                pitch=np.pi + spot.inward_tilt,
            )
        ).pose


# %% opening the door


@dataclass(eq=False, repr=False, kw_only=True)
class PullDoorAjarAction(MovesContainerByItsHandle):
    """
    Pulls a door open by its handle as far as :attr:`ajar_position` and lets go of it.
    """

    ajar_position: float = 0.5
    """
    The joint position the door is pulled to, in radians.
    """

    release_clearance: float = 0.12
    """
    Far enough for the fingers to clear the handle, which stands off the door.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        :return: The allowance of moving a container, and one for the wrist to come
            close to the handle, deeper than the fingers reach around it.
        """
        return [
            *super().create_temporary_collision_rules(),
            AllowCollisionForBodies(bodies={self.grasp_candidate.graspable.root}),
        ]

    def _create_mechanism_goal(self) -> MotionStatechartNode:
        return ArticulateGraspedMechanism(
            tip_link=self.arm.end_effector.tool_frame,
            environment_link=self.grasp_candidate.graspable.root,
            goal_position=self.ajar_position,
        )


@dataclass(eq=False, repr=False, kw_only=True)
class PushDoorOpenAction(MovesToolCenterPoint, SequentialAction, HasArmParameter):
    """
    Lays the closed hand on the inner side of an ajar door, pushes the door to the limit
    of its hinge and lifts the hand off it.
    """

    handle: Handle
    """
    The handle of the door.
    """

    handle_distance_factor: float = 0.9
    """
    How far from the hinge the hand pushes, as a multiple of the distance of the handle.
    """

    hand_height: float = 0.02
    """
    How far the middle of the hand is from the door it lies on, in meters.
    """

    release_clearance: float = 0.1
    """
    How far the hand is lifted off the open door, in meters.
    """

    def create_temporary_collision_rules(self) -> list[CollisionRule]:
        """
        :return: An allowance for the hand and the wrist carrying it to touch the door,
            while the rest of the robot makes way for the door folding down.
        """
        end_effector = self.arm.end_effector
        return [
            AllowCollisionBetweenGroups(
                body_group_a=[
                    *end_effector.bodies_with_collision,
                    end_effector.root.parent_kinematic_structure_entity,
                ],
                body_group_b=[DoorSwing(handle=self.handle).door, self.handle.root],
            )
        ]

    def create_steps(self) -> list[StatechartNode]:
        swing = DoorSwing(handle=self.handle)
        return [
            self.tool_center_point_goal(
                target=self._compute_tool_pose(clearance=0.0), arm=self.arm
            ),
            ArticulateGraspedMechanism(
                tip_link=self.arm.end_effector.tool_frame,
                environment_link=self.handle.root,
                goal_position=swing.hinge.dof.limits.upper.position,
            ),
            self.tool_center_point_goal(
                target=self._compute_tool_pose(clearance=self.release_clearance),
                arm=self.arm,
            ),
        ]

    def _compute_tool_pose(self, *, clearance: float) -> Pose3Dimensional:
        """
        :param clearance: How far the hand is off the inner side of the door, in meters.
        :return: The pose of the tool frame there, pointing at the hinge.
        """
        swing = DoorSwing(handle=self.handle)
        return self.arm.end_effector.tool_frame_goal_for_grasp(
            grasp_pose=swing.compute_hand_pose(
                spot=HandSpotAroundHinge(
                    handle_distance_factor=self.handle_distance_factor,
                    height=swing.inner_side_height + self.hand_height + clearance,
                )
            )
        )


@dataclass(eq=False, repr=False, kw_only=True)
class OpenDishwasherAction(
    SequentialAction, HasGraspCandidateParameter, HasArmParameter
):
    """
    Opens a dishwasher: pulls its door ajar by the handle, leads the closed hand around
    the free edge of the door and pushes the door down from the inside.
    """

    ajar_position: float = PullDoorAjarAction.ajar_position
    """
    The joint position the door is pulled to before the hand changes sides, in radians.
    """

    way_around_edge: list[HandSpotAroundHinge] = field(
        default_factory=lambda: [
            HandSpotAroundHinge(
                handle_distance_factor=1.1, closing_angle=-0.35, inward_tilt=np.pi / 3
            ),
            HandSpotAroundHinge(
                handle_distance_factor=1.4, closing_angle=-0.15, inward_tilt=np.pi / 6
            ),
            HandSpotAroundHinge(handle_distance_factor=1.4, closing_angle=0.2),
        ]
    )
    """
    The spots the hand passes from the handle to the inner side of the ajar door.
    """

    passing_position_threshold: float = 0.03
    """
    How close the hand comes to each spot of :attr:`way_around_edge`, in meters.
    """

    passing_orientation_threshold: float = 0.1
    """
    How closely the hand is turned as each spot of :attr:`way_around_edge` asks, in
    radians.
    """

    def create_steps(self) -> list[StatechartNode]:
        end_effector = self.arm.end_effector
        handle = self.grasp_candidate.graspable
        swing = DoorSwing(handle=handle)
        return [
            PullDoorAjarAction(
                grasp_candidate=self.grasp_candidate,
                arm=self.arm,
                ajar_position=self.ajar_position,
            ),
            SetGripperAction(
                gripper_configuration=end_effector.default_configuration(
                    state_type=GripperState.CLOSE
                )
            ),
            FollowToolCenterPointPathAction(
                arm=self.arm,
                target_locations=PoseTrajectory(
                    poses=[
                        end_effector.tool_frame_goal_for_grasp(
                            grasp_pose=swing.compute_hand_pose(spot=spot)
                        )
                        for spot in self.way_around_edge
                    ]
                ),
                position_threshold=self.passing_position_threshold,
                orientation_threshold=self.passing_orientation_threshold,
            ),
            PushDoorOpenAction(handle=handle, arm=self.arm),
        ]
