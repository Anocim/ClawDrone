"""Helpers for the installable F550 simulation variants."""

NO_CAMERA_VARIANTS = ('f550', 'f550_simple', 'f550_patas')
CAMERA_VARIANTS = tuple(
    f'{base}_mono_cam_down' for base in NO_CAMERA_VARIANTS)
VARIANTS = NO_CAMERA_VARIANTS + CAMERA_VARIANTS


def validate_variant(variant):
    """Return ``variant`` or raise a descriptive error."""
    if variant not in VARIANTS:
        raise ValueError(
            f'Unknown variant {variant!r}. Expected one of: '
            + ', '.join(VARIANTS))
    return variant


def has_camera(variant):
    """Return whether a variant provides the downward Gazebo camera."""
    return validate_variant(variant) in CAMERA_VARIANTS


def default_model(variant):
    """Return the default spawned Gazebo model name for a variant."""
    return f'{validate_variant(variant)}_0'


def base_variant(variant):
    """Return the base model name without the camera suffix."""
    validate_variant(variant)
    if variant in CAMERA_VARIANTS:
        return variant[:-len('_mono_cam_down')]
    return variant
