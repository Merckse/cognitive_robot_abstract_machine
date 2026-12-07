"""
Publishing image masks as grey images, for watching them in an image viewer.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from rclpy.node import Node
from rclpy.publisher import Publisher
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from semantic_digital_twin.datastructures.image_mask import ImageMask

# %% the encoding of the images


class ImageEncoding(StrEnum):
    """
    The pixel encodings of ROS images this module publishes.
    """

    MONO8 = "mono8"
    """
    One unsigned byte of grey per pixel.
    """


# %% publishing


@dataclass(kw_only=True)
class ImageMaskPublisher:
    """
    Publishes image masks on a topic as grey images, see :meth:`ImageMask.to_image`.
    """

    node: Node
    """
    The node to publish through.
    """

    topic: str
    """
    The topic the images are published on.
    """

    _publisher: Publisher = field(init=False)
    """
    Publishes the images.
    """

    def __post_init__(self) -> None:
        """Create the publisher of the images."""
        self._publisher = self.node.create_publisher(Image, self.topic, 1)

    def publish(self, *, mask: ImageMask, centre_region_fraction: float) -> None:
        """
        :param mask: The mask to show.
        :param centre_region_fraction: How wide and high the centre region drawn into
            the image is, as a share of the image's width and height.
        """
        image = mask.to_image(centre_region_fraction=centre_region_fraction)
        height, width = image.shape
        self._publisher.publish(
            Image(
                header=Header(stamp=self.node.get_clock().now().to_msg()),
                height=height,
                width=width,
                encoding=ImageEncoding.MONO8,
                step=width,
                data=image.tobytes(),
            )
        )
