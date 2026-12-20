"""Simple multi-object tracker for YOLO ball detections."""

from dataclasses import dataclass
from math import hypot


@dataclass
class Track:
    track_id: str
    x: float
    y: float
    radius_px: float
    missed: int = 0


class BallTracker:
    """Associate detections with tracks using nearest-center matching."""

    def __init__(self, max_distance_px=100.0, max_missed=10):
        self.max_distance_px = max_distance_px
        self.max_missed = max_missed
        self.tracks = {}
        self.next_id = 1

    def update(self, detections):
        """Update tracks and return (detection, track_id) pairs."""
        candidates = []

        for index, detection in enumerate(detections):
            for track_id, track in self.tracks.items():
                distance = hypot(
                    detection.center_x - track.x,
                    detection.center_y - track.y,
                )

                if distance <= self.max_distance_px:
                    candidates.append((distance, index, track_id))

        candidates.sort()

        assigned_detections = set()
        assigned_tracks = set()
        assignments = {}

        for _, index, track_id in candidates:
            if index in assigned_detections or track_id in assigned_tracks:
                continue

            assigned_detections.add(index)
            assigned_tracks.add(track_id)
            assignments[index] = track_id

        for track in self.tracks.values():
            track.missed += 1

        for index, detection in enumerate(detections):
            if index in assignments:
                track_id = assignments[index]
                track = self.tracks[track_id]
                track.x = detection.center_x
                track.y = detection.center_y
                track.radius_px = (
                    detection.width + detection.height
                ) / 4.0
                track.missed = 0
            else:
                track_id = f'ball_{self.next_id}'
                self.next_id += 1

                self.tracks[track_id] = Track(
                    track_id=track_id,
                    x=detection.center_x,
                    y=detection.center_y,
                    radius_px=(detection.width + detection.height) / 4.0,
                )

                assignments[index] = track_id

        expired = [
            track_id
            for track_id, track in self.tracks.items()
            if track.missed > self.max_missed
        ]

        for track_id in expired:
            del self.tracks[track_id]

        return [
            (detection, assignments[index])
            for index, detection in enumerate(detections)
        ]