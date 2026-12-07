"""
Tests for
:class:`~semantic_digital_twin.adapters.ros.image_mask_publisher.ImageMaskPublisher`:
the image a subscriber receives is the mask's image.
"""

from __future__ import annotations

import threading

import numpy
import pytest

from semantic_digital_twin.adapters.ros.image_mask_publisher import (
    ImageEncoding,
    ImageMaskPublisher,
)
from semantic_digital_twin.datastructures.image_mask import ImageMask

# %% publishing a mask


@pytest.fixture
def mask() -> ImageMask:
    """
    A mask of a 4 by 6 image that shows a thing in its middle.
    """
    pixels = numpy.zeros((4, 6), dtype=bool)
    pixels[1:3, 2:4] = True
    return ImageMask(pixels=pixels)


@pytest.fixture
def received_image(rclpy_node, mask: ImageMask):
    """
    The image a subscriber receives after the mask was published.
    """
    from sensor_msgs.msg import Image

    publisher = ImageMaskPublisher(node=rclpy_node, topic="/test_object_mask")
    received = []
    arrived = threading.Event()

    def receive(image: Image) -> None:
        received.append(image)
        arrived.set()

    rclpy_node.create_subscription(Image, "/test_object_mask", receive, 1)
    for _ in range(50):
        publisher.publish(mask=mask, centre_region_fraction=0.5)
        if arrived.wait(timeout=0.1):
            break
    return received[0]


def test_the_mask_is_published_as_a_grey_image(received_image) -> None:
    assert received_image.encoding == ImageEncoding.MONO8


def test_the_published_image_has_the_mask_size(received_image, mask: ImageMask) -> None:
    assert (received_image.height, received_image.width) == mask.pixels.shape


def test_the_published_image_shows_the_mask(received_image, mask: ImageMask) -> None:
    assert bytes(received_image.data) == (
        mask.to_image(centre_region_fraction=0.5).tobytes()
    )
