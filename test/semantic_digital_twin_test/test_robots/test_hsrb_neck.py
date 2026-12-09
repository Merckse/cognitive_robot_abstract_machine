"""
Tests of the HSRB's neck.
"""

from __future__ import annotations

import pytest

from semantic_digital_twin.robots.hsrb import HSRB, HSRBJoint
from semantic_digital_twin.world import World

# %% joints the neck reads from the robot


@pytest.mark.parametrize("joint_name", [HSRBJoint.HEAD_PAN, HSRBJoint.HEAD_TILT])
def test_neck_covers_every_head_joint(
    hsr_world_copy: World, joint_name: HSRBJoint
) -> None:
    """
    The neck holds both head joints, so the positions the real robot reports for them
    are written into the world.
    """
    [robot] = hsr_world_copy.get_semantic_annotations_by_type(HSRB)
    head_joint = hsr_world_copy.get_connection_by_name(joint_name)

    assert head_joint in robot.get_torso().neck.active_connections
