"""Hybrid OpenCV + YOLO ball tracker (ported from hybrid_tracker.py)."""

from collections import deque
from dataclasses import dataclass
import itertools
from math import hypot
import threading
import time

import numpy as np

from f550_vision.detections import Detection


@dataclass
class Track:
    """Single nearest-center track used by the legacy BallTracker."""

    track_id: str
    x: float
    y: float
    radius_px: float
    missed: int = 0


class BallTracker:
    """Associate detections with tracks using nearest-center matching."""

    def __init__(self, max_distance_px=100.0, max_missed=10):
        """Initialise the nearest-center tracker."""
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


# ---------------- Hybrid OpenCV + YOLO Fusion ----------------
DEFAULT_COLOR_LOWER = (29, 86, 6)
DEFAULT_COLOR_UPPER = (64, 255, 255)


class HybridTrack:
    """Single OpenCV candidate track verified asynchronously by YOLO."""

    def __init__(self, tid, x, y, r, score, reject_after=6):
        """Create a candidate track from one OpenCV blob."""
        self.id = tid
        self.x = float(x)
        self.y = float(y)
        self.r = float(r)
        self.score = float(score)
        self.missed = 0
        self.confirmed_until = 0.0
        self.rejects = 0
        self.yolo_conf = 0.0
        self._reject_after = int(reject_after)

    def is_confirmed(self, now):
        """Return whether YOLO confirmation is still active."""
        return now < self.confirmed_until

    def is_rejected(self, now):
        """Return whether repeated YOLO misses have marked this track false."""
        return self.rejects >= self._reject_after and not self.is_confirmed(now)


def find_color_candidates(
    frame,
    proc_scale=0.5,
    color_lower=DEFAULT_COLOR_LOWER,
    color_upper=DEFAULT_COLOR_UPPER,
    min_radius=3.0,
    min_circularity=0.40,
    min_fill=0.40,
    max_aspect=2.0,
):
    """Find yellow-green circular candidates via OpenCV HSV filtering."""
    import cv2

    small = cv2.resize(
        frame, None, fx=proc_scale, fy=proc_scale, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (3, 3), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, color_lower, color_upper)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for contour in cnts:
        area = cv2.contourArea(contour)
        if area < 4.0:
            continue
        (_, _), radius = cv2.minEnclosingCircle(contour)
        full_radius = radius / proc_scale
        if full_radius < min_radius:
            continue
        perimeter = cv2.arcLength(contour, True)
        circ = (
            4.0 * np.pi * area / (perimeter * perimeter)
            if perimeter > 0.0 else 0.0
        )
        fill = area / (np.pi * radius * radius) if radius > 0.0 else 0.0
        _, _, bw, bh = cv2.boundingRect(contour)
        aspect = max(bw, bh) / max(1, min(bw, bh))
        if circ < min_circularity or fill < min_fill or aspect > max_aspect:
            continue
        moments = cv2.moments(contour)
        if moments['m00'] <= 0.0:
            continue
        cx = moments['m10'] / moments['m00'] / proc_scale
        cy = moments['m01'] / moments['m00'] / proc_scale
        out.append((cx, cy, full_radius, area * circ * circ))
    return out, mask


class HybridBallFusion:
    """
    Fuse fast per-frame OpenCV color tracking with asynchronous YOLO checks.

    Tuned for flexible high-altitude (3 m) detection: a single YOLO detection
    confirms an OpenCV track immediately or publishes directly as a persistent
    YOLO-only track, and small high-altitude tracks are not rejected on brief
    YOLO blinks.
    """

    def __init__(
        self,
        proc_scale=0.5,
        color_lower=DEFAULT_COLOR_LOWER,
        color_upper=DEFAULT_COLOR_UPPER,
        min_radius=3.0,
        min_circularity=0.40,
        min_fill=0.40,
        max_aspect=2.0,
        target_rel=(0.67, 0.50),
        track_max_missed=15,
        confirm_ttl=6.0,
        reject_after=6,
        small_track_radius=12.0,
        yolo_only_ttl=2.5,
        history_len=120,
        reacquire_time=3.0,
        reacquire_dist=180.0,
        allow_unconfirmed=False,
        default_label='tennis-ball',
    ):
        """Initialise fusion parameters and thread-safe state."""
        self.proc_scale = float(proc_scale)
        self.color_lower = tuple(color_lower)
        self.color_upper = tuple(color_upper)
        self.min_radius = float(min_radius)
        self.min_circularity = float(min_circularity)
        self.min_fill = float(min_fill)
        self.max_aspect = float(max_aspect)
        self.target_rel = tuple(target_rel)
        self.track_max_missed = int(track_max_missed)
        self.confirm_ttl = float(confirm_ttl)
        self.reject_after = int(reject_after)
        self.small_track_radius = float(small_track_radius)
        self.yolo_only_ttl = float(yolo_only_ttl)
        self.reacquire_time = float(reacquire_time)
        self.reacquire_dist = float(reacquire_dist)
        self.allow_unconfirmed = bool(allow_unconfirmed)
        self.default_label = str(default_label)

        self.tracks = {}
        self._ids = itertools.count(1)
        self._yolo_ids = itertools.count(1)
        self.history = deque(maxlen=int(history_len))
        self.lock = threading.Lock()
        self.yolo_only = {}
        self.yolo_boxes = []
        self.pts = deque(maxlen=32)
        self.selected_id = None
        self.last_confirmed = None

    def update_tracks(self, seq, cands):
        """Match OpenCV candidates to active tracks and record frame history."""
        with self.lock:
            unmatched = list(range(len(cands)))
            pairs = []
            for track in self.tracks.values():
                for index in unmatched:
                    x, y, radius, _ = cands[index]
                    dist = hypot(x - track.x, y - track.y)
                    if dist < max(60.0, 3.0 * max(radius, track.r)):
                        pairs.append((dist, track.id, index))
            pairs.sort()
            used_t, used_c = set(), set()
            for _, tid, index in pairs:
                if tid in used_t or index in used_c:
                    continue
                track = self.tracks[tid]
                track.x, track.y, track.r, track.score = cands[index]
                track.missed = 0
                used_t.add(tid)
                used_c.add(index)
            for tid, track in list(self.tracks.items()):
                if tid not in used_t:
                    track.missed += 1
                    if track.missed > self.track_max_missed:
                        del self.tracks[tid]
            for index in range(len(cands)):
                if index not in used_c:
                    tid = next(self._ids)
                    self.tracks[tid] = HybridTrack(
                        tid, *cands[index], reject_after=self.reject_after)
            visible = [
                track for track in self.tracks.values() if track.missed == 0
            ]
            self.history.append(
                (seq, [(t.id, t.x, t.y, t.r) for t in visible]))
            return visible

    def _upsert_yolo_only_locked(self, x1, y1, x2, y2, conf, label, now):
        """Insert or update a persistent YOLO-only track by nearest centre."""
        bx = (x1 + x2) / 2.0
        by = (y1 + y2) / 2.0
        size = max(x2 - x1, y2 - y1)
        gate = max(120.0, 2.5 * size)
        best_yid = None
        best_dist = gate
        for yid, entry in self.yolo_only.items():
            if now - entry['ts'] >= self.yolo_only_ttl:
                continue
            ex = (entry['x1'] + entry['x2']) / 2.0
            ey = (entry['y1'] + entry['y2']) / 2.0
            dist = hypot(bx - ex, by - ey)
            if dist < best_dist:
                best_dist = dist
                best_yid = yid
        if best_yid is None:
            best_yid = f'yolo_{next(self._yolo_ids)}'
        self.yolo_only[best_yid] = {
            'x1': float(x1),
            'y1': float(y1),
            'x2': float(x2),
            'y2': float(y2),
            'conf': float(conf),
            'label': str(label),
            'ts': now,
        }

    def _prune_yolo_only_locked(self, now):
        """Drop expired YOLO-only fallback detections."""
        expired = [
            yid for yid, entry in self.yolo_only.items()
            if now - entry['ts'] >= self.yolo_only_ttl
        ]
        for yid in expired:
            del self.yolo_only[yid]

    def apply_yolo(self, seq, boxes, now=None):
        """
        Apply YOLO boxes ``(x1, y1, x2, y2, conf, label)`` for frame ``seq``.

        One YOLO detection above threshold immediately confirms a matching
        OpenCV track (against the ``seq`` snapshot or current visible tracks)
        or creates a persistent YOLO-only detection if OpenCV missed the blob.
        """
        now = time.monotonic() if now is None else now
        with self.lock:
            self.yolo_boxes = [(b[0], b[1], b[2], b[3], b[4]) for b in boxes]
            older = [(s, c) for s, c in self.history if s <= seq]
            if older and seq - older[-1][0] <= 10:
                snap = older[-1][1]
            else:
                snap = [
                    (t.id, t.x, t.y, t.r)
                    for t in self.tracks.values()
                    if t.missed == 0
                ]

            matched_tracks = set()
            for box in boxes:
                x1, y1, x2, y2, conf = box[:5]
                label = box[5] if len(box) > 5 else self.default_label
                bx = (x1 + x2) / 2.0
                by = (y1 + y2) / 2.0
                tol = max(35.0, 1.2 * max(x2 - x1, y2 - y1))

                best = min(
                    snap,
                    key=lambda item: hypot(item[1] - bx, item[2] - by),
                    default=None,
                )
                matched = False
                if best is not None and hypot(best[1] - bx, best[2] - by) < tol:
                    track = self.tracks.get(best[0])
                    if track is not None:
                        track.confirmed_until = now + self.confirm_ttl
                        track.rejects = 0
                        track.yolo_conf = float(conf)
                        matched_tracks.add(track.id)
                        matched = True

                if not matched:
                    live = [
                        t for t in self.tracks.values()
                        if t.missed == 0 and t.id not in matched_tracks
                    ]
                    live_best = min(
                        live,
                        key=lambda t: hypot(t.x - bx, t.y - by),
                        default=None,
                    )
                    if (live_best is not None
                            and hypot(live_best.x - bx, live_best.y - by) < tol):
                        live_best.confirmed_until = now + self.confirm_ttl
                        live_best.rejects = 0
                        live_best.yolo_conf = float(conf)
                        matched_tracks.add(live_best.id)
                        matched = True

                if not matched:
                    self._upsert_yolo_only_locked(
                        x1, y1, x2, y2, conf, label, now)

            for tid, _, _, radius in snap:
                track = self.tracks.get(tid)
                if (track is not None
                        and tid not in matched_tracks
                        and radius >= self.small_track_radius
                        and not track.is_confirmed(now)):
                    track.rejects += 1

            self._prune_yolo_only_locked(now)

    def _reacquire_locked(self, visible, now):
        """Pass confirmation to nearby OpenCV tracks after brief loss."""
        self._prune_yolo_only_locked(now)

        for yid, entry in list(self.yolo_only.items()):
            ax = (entry['x1'] + entry['x2']) / 2.0
            ay = (entry['y1'] + entry['y2']) / 2.0
            best = None
            for track in visible:
                if track.is_rejected(now):
                    continue
                dist = hypot(track.x - ax, track.y - ay)
                if dist < self.reacquire_dist and (best is None or dist < best[0]):
                    best = (dist, track)
            if best is not None:
                _, track = best
                track.confirmed_until = max(
                    track.confirmed_until, now + self.confirm_ttl)
                track.rejects = 0
                track.yolo_conf = max(track.yolo_conf, entry['conf'])
                del self.yolo_only[yid]

        if any(track.is_confirmed(now) for track in visible):
            return
        if (self.last_confirmed is None
                or now - self.last_confirmed[2] >= self.reacquire_time):
            return
        ax, ay, _, until, last_conf = self.last_confirmed
        best = None
        for track in visible:
            if track.is_rejected(now):
                continue
            dist = hypot(track.x - ax, track.y - ay)
            if dist < self.reacquire_dist and (best is None or dist < best[0]):
                best = (dist, track)
        if best is not None:
            _, track = best
            track.confirmed_until = max(track.confirmed_until, until)
            track.rejects = 0
            track.yolo_conf = max(track.yolo_conf, last_conf)

    def _select_locked(self, visible, now):
        """Select primary detection mode and focus coordinates for HUD."""
        self._reacquire_locked(visible, now)
        conf_tracks = [track for track in visible if track.is_confirmed(now)]
        if conf_tracks:
            chosen = next(
                (t for t in conf_tracks if t.id == self.selected_id), None)
            if chosen is None:
                chosen = max(
                    conf_tracks, key=lambda tr: (tr.yolo_conf, tr.score))
            self.selected_id = chosen.id
            self.last_confirmed = (
                chosen.x, chosen.y, now, chosen.confirmed_until, chosen.yolo_conf
            )
            return 'confirmed', chosen.x, chosen.y, chosen.r, chosen
        active_yolo = list(self.yolo_only.values())
        if active_yolo:
            best_box = max(active_yolo, key=lambda b: b['conf'])
            cx = (best_box['x1'] + best_box['x2']) / 2.0
            cy = (best_box['y1'] + best_box['y2']) / 2.0
            rad = max(
                best_box['x2'] - best_box['x1'],
                best_box['y2'] - best_box['y1'],
            ) / 2.0
            return 'yolo', cx, cy, rad, None
        cand = [track for track in visible if not track.is_rejected(now)]
        if cand:
            chosen = max(cand, key=lambda tr: tr.score)
            return 'unconfirmed', chosen.x, chosen.y, chosen.r, chosen
        return 'none', None, None, 0.0, None

    def process_frame(self, frame, seq, now=None):
        """Run fast OpenCV tracking on ``frame`` and fuse with YOLO state."""
        now = time.monotonic() if now is None else now
        cands, mask = find_color_candidates(
            frame,
            proc_scale=self.proc_scale,
            color_lower=self.color_lower,
            color_upper=self.color_upper,
            min_radius=self.min_radius,
            min_circularity=self.min_circularity,
            min_fill=self.min_fill,
            max_aspect=self.max_aspect,
        )
        visible = self.update_tracks(seq, cands)

        with self.lock:
            mode, x, y, radius, track = self._select_locked(visible, now)
            active_yolo = [
                (yid, dict(entry)) for yid, entry in self.yolo_only.items()
            ]
            yolo_boxes = list(self.yolo_boxes)
            visible_snapshot = [
                (
                    t.id, t.x, t.y, t.r,
                    t.is_confirmed(now), t.is_rejected(now), t.yolo_conf,
                )
                for t in visible
            ]

        height, width = frame.shape[:2]
        target = (int(width * self.target_rel[0]), int(height * self.target_rel[1]))
        found = mode in ('confirmed', 'yolo') or (
            mode == 'unconfirmed' and self.allow_unconfirmed)
        status = {
            'found': found,
            'confirmed': mode == 'confirmed',
            'mode': mode,
            'x': int(x) if x is not None else None,
            'y': int(y) if y is not None else None,
            'error_x': int((x - target[0]) / (width / 2.0) * 100) if x is not None else 0,
            'error_y': int((y - target[1]) / (height / 2.0) * 100) if y is not None else 0,
            'yolo_conf': round(track.yolo_conf, 3) if track else 0.0,
            'tracks': len(visible_snapshot),
            'rejected': sum(1 for item in visible_snapshot if item[5]),
        }

        tracked_detections = []
        for tid, tx, ty, tr, is_conf, is_rej, yconf in visible_snapshot:
            if is_conf or (self.allow_unconfirmed and not is_rej):
                diam = max(2.0 * tr, 1.0)
                det = Detection(
                    center_x=float(tx),
                    center_y=float(ty),
                    width=float(diam),
                    height=float(diam),
                    score=float(yconf if yconf > 0.0 else 1.0),
                    class_id=0,
                    label=self.default_label,
                )
                tracked_detections.append((det, f'ball_{tid}'))

        for yid, entry in active_yolo:
            x1, y1, x2, y2 = entry['x1'], entry['y1'], entry['x2'], entry['y2']
            det = Detection(
                center_x=float((x1 + x2) / 2.0),
                center_y=float((y1 + y2) / 2.0),
                width=float(max(x2 - x1, 1.0)),
                height=float(max(y2 - y1, 1.0)),
                score=float(entry['conf']),
                class_id=0,
                label=str(entry['label']),
            )
            tracked_detections.append((det, yid))

        draw_ctx = {
            'yolo_boxes': yolo_boxes,
            'visible': visible_snapshot,
            'mode': mode,
            'x': x,
            'y': y,
            'r': radius,
            'target': target,
        }
        return tracked_detections, status, mask, draw_ctx

    def draw(self, frame, draw_ctx, status, opencv_fps, yolo_fps):
        """Render the hybrid_tracker.py overlay onto a copy of ``frame``."""
        import cv2

        out = frame.copy()
        for x1, y1, x2, y2, _ in draw_ctx['yolo_boxes']:
            cv2.rectangle(
                out, (int(x1), int(y1)), (int(x2), int(y2)), (255, 120, 0), 1)
        for _, tx, ty, tr, is_conf, is_rej, _ in draw_ctx['visible']:
            col = (
                (0, 200, 0) if is_conf
                else ((0, 0, 255) if is_rej else (0, 200, 255))
            )
            cv2.circle(out, (int(tx), int(ty)), max(4, int(tr)), col, 2)
            if is_rej:
                cv2.putText(
                    out, 'X', (int(tx) - 6, int(ty) - int(tr) - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        mode = draw_ctx['mode']
        x, y = draw_ctx['x'], draw_ctx['y']
        target = draw_ctx['target']
        self.pts.appendleft(
            (int(x), int(y)) if x is not None and mode != 'unconfirmed' else None)
        for index in range(1, len(self.pts)):
            if self.pts[index - 1] and self.pts[index]:
                cv2.line(
                    out, self.pts[index - 1], self.pts[index],
                    (0, 0, 255), max(1, int(8 / (index ** 0.5))))
        if x is not None:
            cv2.circle(out, (int(x), int(y)), 5, (0, 0, 255), -1)
        cv2.drawMarker(out, target, (255, 200, 0), cv2.MARKER_CROSS, 30, 2)

        height = out.shape[0]
        col = {
            'confirmed': (0, 220, 0),
            'yolo': (255, 160, 0),
            'unconfirmed': (0, 200, 255),
        }.get(mode, (200, 200, 200))
        line1 = (
            f"{mode.upper()}  eX:{status['error_x']:+d} eY:{status['error_y']:+d}"
            if x is not None else 'NO BALL'
        )
        line2 = f'OpenCV {opencv_fps:4.1f} FPS | YOLO {yolo_fps:3.1f} FPS'
        for txt, yy, color in (
            (line1, height - 38, col),
            (line2, height - 14, (255, 255, 255)),
        ):
            cv2.putText(
                out, txt, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(
                out, txt, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color,
                2 if yy == height - 38 else 1)
        return out
