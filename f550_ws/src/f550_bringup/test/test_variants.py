"""Tests for the variant classification helpers."""

import pytest

from f550_bringup.variants import (
    CAMERA_VARIANTS,
    NO_CAMERA_VARIANTS,
    VARIANTS,
    base_variant,
    default_model,
    has_camera,
    validate_variant,
)


def test_all_camera_variants_are_detected():
    for variant in CAMERA_VARIANTS:
        assert has_camera(variant) is True


def test_no_camera_variants_are_detected():
    for variant in NO_CAMERA_VARIANTS:
        assert has_camera(variant) is False


def test_unknown_variant_is_rejected():
    with pytest.raises(ValueError):
        validate_variant('f550_detailed')


def test_default_model_uses_the_gazebo_suffix():
    assert default_model('f550') == 'f550_0'
    assert default_model('f550_simple_mono_cam_down') == (
        'f550_simple_mono_cam_down_0')


def test_base_variant_removes_the_camera_suffix():
    assert base_variant('f550_patas_mono_cam_down') == 'f550_patas'
    assert base_variant('f550') == 'f550'


def test_variant_lists_are_consistent():
    assert len(VARIANTS) == 6
    assert set(VARIANTS) == set(NO_CAMERA_VARIANTS + CAMERA_VARIANTS)
