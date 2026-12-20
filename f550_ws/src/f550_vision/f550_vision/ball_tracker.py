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


# ---------------- Hybrid OpenCV + YOLO Fusion ----------------
DEFAULT_COLOR_LOWER = (29, 86, 6)
DEFAULT_COLOR_UPPER = (64, 255, 255)


class HybridTrack:
    """Single OpenCV candidate track verified asynchronously by YOLO."""

    def __init__(self, tid, x, y, r, score, reject_after=2):
        self.id = tid
        self.x = float(x)
        self.y = float(y)
        self.r = float(r)
        self.score = float(score)
        self.missed = 0
        self.confirmed_until = 0.0
        self.rejects = 0
        self.yolo_conf = 0.0
        self._reject_after = reject_after

    def is_confirmed(self, now):
        return now < self.confirmed_until

    def is_rejected(self, now):
        return self.rejects >= self._reject_after and not self.is_confirmed(now)


def find_color_candidates(
    frame,
    proc_scale=0.5,
    color_lower=DEFAULT_COLOR_LOWER,
    color_upper=DEFAULT_COLOR_UPPER,
    min_radius=5.0,
    min_circularity=0.55,
    min_fill=0.50,
    max_aspect=1.8,
):
    """Find yellow-green circular candidates via OpenCV HSV filtering."""
    import cv2

    small = cv2.resize(
        frame, None, fx=proc_scale, fy=proc_scale, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, color_lower, color_upper)
    mask = cv2.dilate(cv2.erode(mask, None, iterations=1), None, iterations=1)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 4:
            continue
        (_, _), r = cv2.minEnclosingCircle(c)
        if r / proc_scale < min_radius:
            continue
        per = cv2.arcLength(c, True)
        circ = 4.0 * np.pi * area / (per * per) if per > 0 else 0.0
        fill = area / (np.pi * r * r) if r > 0 else 0.0
        _, _, bw, bh = cv2.boundingRect(c)
        aspect = max(bw, bh) / max(1, min(bw, bh))
        if circ < min_circularity or fill < min_fill or aspect > max_aspect:
            continue
        moments = cv2.moments(c)
        if moments['m00'] <= 0:
            continue
        cx = moments['m10'] / moments['m00'] / proc_scale
        cy = moments['m01'] / moments['m00'] / proc_scale
        out.append((cx, cy, r / proc_scale, area * circ * circ))
    return out, mask


class HybridBallFusion:
    """
    Fuse fast per-frame OpenCV color tracking with asynchronous YOLO checks.

    Mirrors ``hybrid_tracker.py`` while returning all active confirmed/fallback
    detections so ROS 2 consumers (``Detection2DArray``) see every valid ball.
    """

    def __init__(
        self,
        proc_scale=0.5,
        color_lower=DEFAULT_COLOR_LOWER,
        color_upper=DEFAULT_COLOR_UPPER,
        min_radius=5.0,
        min_circularity=0.55,
        min_fill=0.50,
        max_aspect=1.8,
        target_rel=(0.67, 0.50),
        track_max_missed=10,
        confirm_ttl=3.0,
        reject_after=2,
        yolo_only_ttl=0.8,
        history_len=90,
        reacquire_time=1.0,
        reacquire_dist=120.0,
        allow_unconfirmed=False,
        default_label='tennis-ball',
    ):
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
        self.yolo_only_ttl = float(yolo_only_ttl)
        self.reacquire_time = float(reacquire_time)
        self.reacquire_dist = float(reacquire_dist)
        self.allow_unconfirmed = bool(allow_unconfirmed)
        self.default_label = str(default_label)

        self.tracks = {}
        self._ids = itertools.count(1)
        self.history = deque(maxlen=int(history_len))
        self.lock = threading.Lock()
        self.yolo_only = []         # list of (x1, y1, x2, y2, conf, label, ts)
        self.yolo_boxes = []        # latest YOLO boxes for visualization
        self.pts = deque(maxlen=32)
        self.selected_id = None
        self.last_confirmed = None  # (x, y, ts, confirmed_until)

    def update_tracks(self, seq, cands):
        """Match OpenCV candidates to active tracks and record frame history."""
        with self.lock:
            unmatched = list(range(len(cands)))
            pairs = []
            for t in self.tracks.values():
                for i in unmatched:
                    x, y, r, _ = cands[i]
                    d = hypot(x - t.x, y - t.y)
                    if d < max(60.0, 3.0 * max(r, t.r)):
                        pairs.append((d, t.id, i))
            pairs.sort()
            used_t, used_c = set(), set()
            for _, tid, i in pairs:
                if tid in used_t or i in used_c:
                    continue
                t = self.tracks[tid]
                t.x, t.y, t.r, t.score = cands[i]
                t.missed = 0
                used_t.add(tid)
                used_c.add(i)
            for tid, t in list(self.tracks.items()):
                if tid not in used_t:
                    t.missed += 1
                    if t.missed > self.track_max_missed:
                        del self.tracks[tid]
            for i in range(len(cands)):
                if i not in used_c:
                    tid = next(self._ids)
                    self.tracks[tid] = HybridTrack(
                        tid, *cands[i], reject_after=self.reject_after)
            visible = [t for t in self.tracks.values() if t.missed == 0]
            self.history.append(
                (seq, [(t.id, t.x, t.y, t.r) for t in visible]))
            return visible

    def apply_yolo(self, seq, boxes, now=None):
        """
        Apply YOLO boxes ``(x1, y1, x2, y2, conf, label)`` for frame ``seq``.

        Matches against the OpenCV track snapshot captured for ``seq``.
        """
        now = time.monotonic() if now is None else now
        with self.lock:
            self.yolo_boxes = [(b[0], b[1], b[2], b[3], b[4]) for b in boxes]
            older = [(s, c) for s, c in self.history if s <= seq]
            if not older or seq - older[-1][0] > 3:
                return
            snap = older[-1][1]
            matched_tracks = set()
            unmatched_boxes = []
            for box in boxes:
                x1, y1, x2, y2, conf = box[:5]
                label = box[5] if len(box) > 5 else self.default_label
                bx, by = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                tol = max(15.0, 0.75 * max(x2 - x1, y2 - y1))
                best = min(
                    snap,
                    key=lambda c: hypot(c[1] - bx, c[2] - by),
                    default=None,
                )
                if best is not None and hypot(best[1] - bx, best[2] - by) < tol:
                    t = self.tracks.get(best[0])
                    if t is not None:
                        t.confirmed_until = now + self.confirm_ttl
                        t.rejects = 0
                        t.yolo_conf = float(conf)
                        matched_tracks.add(t.id)
                        continue
                unmatched_boxes.append((x1, y1, x2, y2, float(conf), label, now))
            for tid, _, _, _ in snap:
                t = self.tracks.get(tid)
                if t is not None and tid not in matched_tracks:
                    t.rejects += 1
            if unmatched_boxes:
                self.yolo_only = unmatched_boxes
            else:
                self.yolo_only = [
                    b for b in self.yolo_only
                    if now - b[6] < self.yolo_only_ttl
                ]

    def _reacquire_locked(self, visible, now):
        """Pass confirmation to a nearby new track after a brief loss."""
        if any(t.is_confirmed(now) for t in visible):
            return
        anchors = []
        if (self.last_confirmed
                and now - self.last_confirmed[2] < self.reacquire_time):
            anchors.append((
                self.last_confirmed[0],
                self.last_confirmed[1],
                self.last_confirmed[3],
            ))
        active_yolo = [
            b for b in self.yolo_only if now - b[6] < self.yolo_only_ttl
        ]
        for x1, y1, x2, y2, _, _, _ in active_yolo:
            anchors.append(((x1 + x2) / 2.0, (y1 + y2) / 2.0, now + self.confirm_ttl))
        best = None
        for ax, ay, until in anchors:
            for t in visible:
                if t.is_rejected(now):
                    continue
                d = hypot(t.x - ax, t.y - ay)
                if d < self.reacquire_dist and (best is None or d < best[0]):
                    best = (d, t, until)
        if best:
            _, t, until = best
            t.confirmed_until = max(t.confirmed_until, until)
            self.yolo_only = []

    def _select_locked(self, visible, now):
        self._reacquire_locked(visible, now)
        conf_tracks = [t for t in visible if t.is_confirmed(now)]
        if conf_tracks:
            t = next((t for t in conf_tracks if t.id == self.selected_id), None)
            if t is None:
                t = max(conf_tracks, key=lambda tr: (tr.yolo_conf, tr.score))
            self.selected_id = t.id
            self.last_confirmed = (t.x, t.y, now, t.confirmed_until)
            return 'confirmed', t.x, t.y, t.r, t
        active_yolo = [
            b for b in self.yolo_only if now - b[6] < self.yolo_only_ttl
        ]
        if active_yolo:
            x1, y1, x2, y2, conf, _, _ = max(active_yolo, key=lambda b: b[4])
            return 'yolo', (x1 + x2) / 2.0, (y1 + y2) / 2.0, max(x2 - x1, y2 - y1) / 2.0, None
        cand = [t for t in visible if not t.is_rejected(now)]
        if cand:
            t = max(cand, key=lambda tr: tr.score)
            return 'unconfirmed', t.x, t.y, t.r, t
        return 'none', None, None, 0.0, None

    def process_frame(self, frame, seq, now=None):
        """
        Run fast OpenCV tracking on ``frame`` and fuse with latest YOLO state.

        Returns ``(tracked_detections, status_dict, mask, draw_context)``.
        ``tracked_detections`` is a list of ``(Detection, track_id)`` tuples
        ready to publish on ``Detection2DArray``.
        """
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
            mode, x, y, r, track = self._select_locked(visible, now)
            active_yolo = [
                b for b in self.yolo_only if now - b[6] < self.yolo_only_ttl
            ]
            yolo_boxes = list(self.yolo_boxes)
            visible_snapshot = [
                (t.id, t.x, t.y, t.r, t.is_confirmed(now), t.is_rejected(now), t.yolo_conf)
                for t in visible
            ]

        h, w = frame.shape[:2]
        target = (int(w * self.target_rel[0]), int(h * self.target_rel[1]))
        found = mode in ('confirmed', 'yolo') or (
            mode == 'unconfirmed' and self.allow_unconfirmed)
        status = {
            'found': found,
            'confirmed': mode == 'confirmed',
            'mode': mode,
            'x': int(x) if x is not None else None,
            'y': int(y) if y is not None else None,
            'error_x': int((x - target[0]) / (w / 2.0) * 100) if x is not None else 0,
            'error_y': int((y - target[1]) / (h / 2.0) * 100) if y is not None else 0,
            'yolo_conf': round(track.yolo_conf, 3) if track else 0.0,
            'tracks': len(visible_snapshot),
            'rejected': sum(1 for item in visible_snapshot if item[5]),
        }

        tracked_detections = []
        # 1. All confirmed OpenCV tracks (30 Hz smooth tracking)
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

        # 2. YOLO-only fallback detections (balls missed by HSV color filter)
        for idx, (x1, y1, x2, y2, conf, label, _) in enumerate(active_yolo, start=1):
            det = Detection(
                center_x=float((x1 + x2) / 2.0),
                center_y=float((y1 + y2) / 2.0),
                width=float(max(x2 - x1, 1.0)),
                height=float(max(y2 - y1, 1.0)),
                score=float(conf),
                class_id=0,
                label=str(label),
            )
            tracked_detections.append((det, f'yolo_{idx}'))

        draw_ctx = {
            'yolo_boxes': yolo_boxes,
            'visible': visible_snapshot,
            'mode': mode,
            'x': x,
            'y': y,
            'r': r,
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
            col = (0, 200, 0) if is_conf else ((0, 0, 255) if is_rej else (0, 200, 255))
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
        for i in range(1, len(self.pts)):
            if self.pts[i - 1] and self.pts[i]:
                cv2.line(
                    out, self.pts[i - 1], self.pts[i],
                    (0, 0, 255), max(1, int(8 / (i ** 0.5))))
        if x is not None:
            cv2.circle(out, (int(x), int(y)), 5, (0, 0, 255), -1)
        cv2.drawMarker(out, target, (255, 200, 0), cv2.MARKER_CROSS, 30, 2)

        h = out.shape[0]
        col = {
            'confirmed': (0, 220, 0),
            'yolo': (255, 160, 0),
            'unconfirmed': (0, 200, 255),
        }.get(mode, (200, 200, 200))
        line1 = (
            f"{mode.upper()}  eX:{status['error_x']:+d} eY:{status['error_y']:+d}"
            if x is not None else 'KEIN BALL'
        )
        line2 = f'OpenCV {opencv_fps:4.1f} FPS | YOLO {yolo_fps:3.1f} FPS'
        for txt, yy, c in ((line1, h - 38, col), (line2, h - 14, (255, 255, 255))):
            cv2.putText(out, txt, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(
                out, txt, (10, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c,
                2 if yy == h - 38 else 1)
        return out
