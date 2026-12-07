"""
The pixels of a camera image that show one thing.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum

import numpy
from numpy.typing import NDArray

# %% a rectangle of pixels


@dataclass(kw_only=True)
class PixelRectangle:
    """
    A rectangle in an image, in pixel coordinates, its borders included.
    """

    first_row: float
    """
    The row of the top border.
    """

    last_row: float
    """
    The row of the bottom border.
    """

    first_column: float
    """
    The column of the left border.
    """

    last_column: float
    """
    The column of the right border.
    """

    def contains(self, *, row: float, column: float) -> bool:
        """
        :return: Whether the point at ``row`` and ``column`` lies in the rectangle.
        """
        return (
            self.first_row <= row <= self.last_row
            and self.first_column <= column <= self.last_column
        )


# %% a mask of one thing


class MaskImageShade(IntEnum):
    """
    The grey values a mask is shown in by :meth:`ImageMask.to_image`.
    """

    BACKGROUND = 0
    """
    A pixel that does not show the thing.
    """

    CENTRE_REGION_BORDER = 128
    """
    A pixel on the border of the centre region.
    """

    OBJECT = 255
    """
    A pixel that shows the thing.
    """


@dataclass(kw_only=True)
class ImageMask:
    """
    The pixels of a camera image that show one thing.
    """

    pixels: NDArray[numpy.bool_]
    """
    For every pixel of the image, rows first, whether it shows the thing.
    """

    def centre_region(self, *, centre_region_fraction: float) -> PixelRectangle:
        """
        :param centre_region_fraction: How wide and high the centre region is, as a
            share of the image's width and height.
        :return: The region in the middle of the image.
        """
        height, width = self.pixels.shape
        margin_fraction = (1 - centre_region_fraction) / 2
        return PixelRectangle(
            first_row=margin_fraction * height,
            last_row=(1 - margin_fraction) * height,
            first_column=margin_fraction * width,
            last_column=(1 - margin_fraction) * width,
        )

    def is_centred(self, *, centre_region_fraction: float) -> bool:
        """
        :param centre_region_fraction: How wide and high the centre region is, as a
            share of the image's width and height.
        :return: Whether the thing is in the image and the middle of its pixels lies in
            the centre region.
        """
        rows, columns = numpy.nonzero(self.pixels)
        if rows.size == 0:
            return False
        return self.centre_region(
            centre_region_fraction=centre_region_fraction
        ).contains(row=float(rows.mean()), column=float(columns.mean()))

    def to_image(self, *, centre_region_fraction: float) -> NDArray[numpy.uint8]:
        """
        :param centre_region_fraction: How wide and high the centre region is, as a
            share of the image's width and height.
        :return: A grey image of the mask in the shades of :class:`MaskImageShade`, with
            the border of the centre region drawn under the thing.
        """
        height, width = self.pixels.shape
        region = self.centre_region(centre_region_fraction=centre_region_fraction)
        first_row, last_row = (
            min(round(row), height - 1) for row in (region.first_row, region.last_row)
        )
        first_column, last_column = (
            min(round(column), width - 1)
            for column in (region.first_column, region.last_column)
        )
        image = numpy.full(self.pixels.shape, MaskImageShade.BACKGROUND, numpy.uint8)
        image[[first_row, last_row], first_column : last_column + 1] = (
            MaskImageShade.CENTRE_REGION_BORDER
        )
        image[first_row : last_row + 1, [first_column, last_column]] = (
            MaskImageShade.CENTRE_REGION_BORDER
        )
        image[self.pixels] = MaskImageShade.OBJECT
        return image
