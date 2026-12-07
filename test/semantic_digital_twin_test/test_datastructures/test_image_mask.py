"""
Tests for :class:`~semantic_digital_twin.datastructures.image_mask.ImageMask`: whether
the thing a mask shows lies in the centre region of the image.
"""

from __future__ import annotations

import numpy
import pytest

from semantic_digital_twin.datastructures.image_mask import ImageMask, MaskImageShade

# %% whether the masked thing is centred


@pytest.fixture
def empty_pixels() -> numpy.ndarray:
    """
    The pixels of a 100 by 200 image that shows nothing of the thing.
    """
    return numpy.zeros((100, 200), dtype=bool)


def test_a_thing_not_in_the_image_is_not_centred(empty_pixels: numpy.ndarray) -> None:
    """
    A mask without pixels has no middle to lie anywhere.
    """
    assert not ImageMask(pixels=empty_pixels).is_centred(centre_region_fraction=0.5)


def test_a_thing_in_the_middle_of_the_image_is_centred(
    empty_pixels: numpy.ndarray,
) -> None:
    """
    A blob around the image's centre lies in any centre region.
    """
    empty_pixels[45:55, 90:110] = True

    assert ImageMask(pixels=empty_pixels).is_centred(centre_region_fraction=0.1)


def test_a_thing_in_a_corner_of_the_image_is_not_centred(
    empty_pixels: numpy.ndarray,
) -> None:
    """
    A blob in the top left corner lies outside the centre region.
    """
    empty_pixels[0:10, 0:10] = True

    assert not ImageMask(pixels=empty_pixels).is_centred(centre_region_fraction=0.5)


@pytest.mark.parametrize(
    "column, is_centred",
    [(50, True), (49, False), (150, True), (151, False)],
    ids=["left edge", "left of it", "right edge", "right of it"],
)
def test_the_centre_region_spans_the_given_share_of_the_image_width(
    empty_pixels: numpy.ndarray, column: int, is_centred: bool
) -> None:
    """
    A centre region of half the image reaches from a quarter to three quarters of its
    width.
    """
    empty_pixels[50, column] = True

    assert (
        ImageMask(pixels=empty_pixels).is_centred(centre_region_fraction=0.5)
        is is_centred
    )


def test_a_thing_whose_middle_is_centred_counts_although_it_reaches_the_border(
    empty_pixels: numpy.ndarray,
) -> None:
    """
    Only the middle of the thing's pixels matters, not how far it spreads.
    """
    empty_pixels[40:60, 0:200] = True

    assert ImageMask(pixels=empty_pixels).is_centred(centre_region_fraction=0.2)


# %% the image a mask is shown as


@pytest.fixture
def shown_mask(empty_pixels: numpy.ndarray) -> numpy.ndarray:
    """
    The image of a mask whose thing covers the top left corner and the middle of the
    left border of a centre region of half the image.
    """
    empty_pixels[0:5, 0:5] = True
    empty_pixels[50, 50] = True
    return ImageMask(pixels=empty_pixels).to_image(centre_region_fraction=0.5)


def test_the_thing_is_shown_as_the_object_shade(shown_mask: numpy.ndarray) -> None:
    assert shown_mask[2, 2] == MaskImageShade.OBJECT


def test_the_border_of_the_centre_region_is_drawn(shown_mask: numpy.ndarray) -> None:
    """
    The centre region of half of a 100 by 200 image reaches from row 25 to 75 and from
    column 50 to 150.
    """
    assert [
        shown_mask[25, 100],
        shown_mask[75, 100],
        shown_mask[40, 50],
        shown_mask[40, 150],
    ] == [MaskImageShade.CENTRE_REGION_BORDER] * 4


def test_the_thing_is_shown_over_the_border(shown_mask: numpy.ndarray) -> None:
    assert shown_mask[50, 50] == MaskImageShade.OBJECT


def test_the_rest_is_shown_as_background(shown_mask: numpy.ndarray) -> None:
    assert [shown_mask[90, 190], shown_mask[50, 100]] == [MaskImageShade.BACKGROUND] * 2


def test_a_centre_region_as_large_as_the_image_is_drawn_inside_it(
    empty_pixels: numpy.ndarray,
) -> None:
    """
    The border of a centre region covering the whole image runs along its last row and
    column instead of past them.
    """
    image = ImageMask(pixels=empty_pixels).to_image(centre_region_fraction=1.0)

    assert [image[99, 100], image[50, 199]] == [MaskImageShade.CENTRE_REGION_BORDER] * 2
