"""Unit tests for the viewer's raw/annotated frame selection."""

import pytest

from f550_vision.view_source import FrameSourceSelector


def test_raw_is_used_until_annotations_arrive():
    """Without annotated frames the viewer shows the raw camera."""
    selector = FrameSourceSelector(timeout_sec=1.0)
    assert selector.use_raw(now=10.0)
    assert not selector.use_annotated(now=10.0)


def test_annotated_frames_take_over_when_detector_starts():
    """An annotated frame switches the viewer even if it arrives late."""
    selector = FrameSourceSelector(timeout_sec=1.0)
    selector.note_annotated(now=10.0)
    assert selector.use_annotated(now=10.5)
    assert not selector.use_raw(now=10.5)


def test_raw_returns_when_detector_stops():
    """The viewer falls back to raw frames after the annotated timeout."""
    selector = FrameSourceSelector(timeout_sec=1.0)
    selector.note_annotated(now=10.0)
    assert selector.use_annotated(now=11.0)
    assert selector.use_raw(now=11.01)
    selector.note_annotated(now=12.0)
    assert selector.use_annotated(now=12.2)


def test_annotations_can_be_disabled():
    """prefer_annotated=False keeps the viewer on the raw stream."""
    selector = FrameSourceSelector(prefer_annotated=False)
    selector.note_annotated(now=1.0)
    assert selector.use_raw(now=1.0)


def test_timeout_must_be_positive():
    """A non-positive timeout would disable the fallback."""
    with pytest.raises(ValueError):
        FrameSourceSelector(timeout_sec=0)
