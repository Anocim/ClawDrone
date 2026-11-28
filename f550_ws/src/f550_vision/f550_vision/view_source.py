"""Choose the camera frame shown by the viewer (raw or annotated)."""

import time


class FrameSourceSelector:
    """
    Prefer annotated frames while they keep arriving, else use raw ones.

    The annotated stream comes from the detector, which may be started before
    or after the viewer, so the decision is based on the last arrival time
    instead of a flag fixed at startup.
    """

    def __init__(self, timeout_sec=1.0, prefer_annotated=True):
        """Configure the fallback delay and whether annotations are preferred."""
        if timeout_sec <= 0:
            raise ValueError('annotated_timeout_sec must be positive')
        self._timeout = float(timeout_sec)
        self._prefer_annotated = bool(prefer_annotated)
        self._last_annotated = None

    def note_annotated(self, now=None):
        """Remember that an annotated frame has just arrived."""
        self._last_annotated = time.monotonic() if now is None else now

    def use_annotated(self, now=None):
        """Return True while annotated frames are recent enough to be shown."""
        if not self._prefer_annotated or self._last_annotated is None:
            return False
        now = time.monotonic() if now is None else now
        return now - self._last_annotated <= self._timeout

    def use_raw(self, now=None):
        """Return True when the raw camera frame should be shown."""
        return not self.use_annotated(now)
