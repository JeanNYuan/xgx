"""Pure perception state, without camera/UART/motor imports.

Input detections are (color, cx, cy, (x,y,w,h)). Output Sample describes the
EXACT detection drawn and transmitted this frame. A missing detection always
produces LOST, even when identity is remembered for reacquisition.
"""

import math

try:
    from time import ticks_diff as elapsed
except ImportError:

    def elapsed(now, before):
        return now - before


try:
    from . import vision_config as C
except ImportError:
    import vision_config as C

TRACKING, TARGET_READY, LOST = 1, 2, 8


class Sample:
    def __init__(self, detection=None, state=TRACKING):
        self.color = "?"
        self.dx = self.dy = self.deg = 0
        self.aligned = False
        self.state = LOST
        self.rect = None
        if detection is None:
            return
        self.color, cx, cy, self.rect = detection
        self.dx = int(cx - C.CENTER_X)
        raw_dy = int(cy - C.CENTER_Y)
        self.dy = C.Y_SIGN * raw_dy
        self.deg = int(math.degrees(math.atan(self.dx / C.FOCAL_PX)) * 100)
        self.state = state
        self.aligned = (
            abs(self.dx) <= C.ALIGN_X_PX
            and abs(raw_dy) <= C.ALIGN_Y_PX
            and abs(self.deg) <= C.BLOCK_ALIGN_DEG_X100
        )


def _majority(votes):
    # RGB order deliberately retains the original tie-breaking rule.
    return max("RGB", key=lambda color: votes.get(color, 0))


def _rightmost(detections, color=None, taken=None):
    """Select without allocating a filtered list on every camera frame."""
    best = None
    for detection in detections:
        if color is not None and detection[0] != color:
            continue
        if taken is not None and detection[0] in taken:
            continue
        if best is None or detection[1] > best[1]:
            best = detection
    return best


class MiddleTracker:
    """Count physical passages, then freeze the SECOND object's identity.

    Color order is not hard-coded. The old detector thresholds are preserved:
    a large x retreat, or a color change +10px retreat, starts a new passage.
    No cached geometry is sent to the controller after a lost frame.
    """

    def __init__(self):
        self.passage = None
        self.count = 0
        self.color = None

    def update(self, detections, now):
        detection = _rightmost(detections, self.color)
        if detection is None:
            if (
                self.color is None
                and self.passage is not None
                and elapsed(now, self.passage["last"]) > C.MIDDLE_GAP_MS
            ):
                self.passage = None
            return Sample()
        color, cx, cy, rect = detection
        previous = self.passage
        retreat = False
        if previous is not None and self.color is None:
            changed = color != _majority(previous["votes"])
            retreat = cx < previous["x"] - C.MIDDLE_BACKTRACK_PX or (
                changed and cx < previous["x"] - 10
            )
        if previous is None or retreat or elapsed(now, previous["last"]) > C.MIDDLE_GAP_MS:
            previous = {
                "x": cx,
                "last": now,
                "frames": 0,
                "votes": {},
                "counted": False,
                "minimum": C.MIDDLE_NEW_FRAMES if retreat else C.MIDDLE_FIRST_FRAMES,
            }
            self.passage = previous
        previous["x"] = previous["x"] * 0.7 + cx * 0.3
        previous["last"] = now
        previous["frames"] += 1
        previous["votes"][color] = previous["votes"].get(color, 0) + 1
        if (
            self.color is None
            and not previous["counted"]
            and previous["frames"] >= previous["minimum"]
        ):
            previous["counted"] = True
            self.count += 1
            if self.count == 2:
                self.color = _majority(previous["votes"])
        if self.color is None or color != self.color:
            return Sample()
        # State=2 requests parking. aligned is an independent precision gate.
        return Sample(
            detection, TARGET_READY if abs(cx - C.CENTER_X) <= C.MIDDLE_CENTER_BAND_PX else TRACKING
        )


class PickupTracker:
    def __init__(self):
        self.color = None

    def update(self, detections, taken):
        detection = _rightmost(detections, self.color, taken)
        if detection is None:
            return Sample()
        self.color = detection[0]
        sample = Sample(detection)
        sample.state = TARGET_READY if sample.aligned else TRACKING
        return sample


class RingTracker:
    def __init__(self, target, now):
        self.target = target
        self.started = now

    def update(self, detections, now):
        if elapsed(now, self.started) < C.RING_GRACE_MS:
            return Sample()
        detection = _rightmost(detections, self.target)
        if detection is None:
            return Sample()
        # A real ring's first visible frame requests stopping, not just x +/-30.
        sample = Sample(detection)
        sample.state = TARGET_READY
        sample.aligned = (
            abs(sample.dx) <= C.ALIGN_X_PX
            and abs(sample.dy) <= C.ALIGN_Y_PX
            and abs(sample.deg) <= C.RING_ALIGN_DEG_X100
        )
        return sample


class VisionSession:
    """One owner of phase/session transitions; each tracker owns its state."""

    def __init__(self):
        self.session = 1
        self.phase = 1
        self.target = "?"
        self.mode = "middle"
        self.taken = set()
        self.middle = MiddleTracker()
        self.pickup = PickupTracker()
        self.ring = None

    def command(self, text, now):
        parts = text.strip().split(",")
        if parts[0] == "$STOP":
            return True  # Perception stays alive; motor ownership is on F407.
        if parts[0] not in ("$MIDDLE", "$PHASE"):
            return False
        try:
            sid = int(parts[1])
            phase = 1 if parts[0] == "$MIDDLE" else int(parts[2])
            target = "?" if parts[0] == "$MIDDLE" else parts[3].upper()
        except (ValueError, IndexError):
            return False
        if (
            len(parts) != (2 if parts[0] == "$MIDDLE" else 4)
            or not 0 < sid <= 0xFFFFFFFF
            or not 1 <= phase <= 6
            or target not in ("?", "R", "G", "B")
        ):
            return False
        mode = "middle" if parts[0] == "$MIDDLE" else ("pickup" if phase <= 3 else "ring")
        if (sid, phase, target, mode) == (self.session, self.phase, self.target, self.mode):
            return True  # Retry is idempotent: never reset the ring grace timer.
        if sid != self.session:
            self.taken.clear()
        elif self.mode == "pickup" and self.pickup.color is not None and phase != self.phase:
            self.taken.add(self.pickup.color)
        self.session, self.phase, self.target, self.mode = sid, phase, target, mode
        if mode == "middle":
            self.middle = MiddleTracker()
        elif mode == "pickup":
            self.pickup = PickupTracker()
        else:
            self.ring = RingTracker(target, now)
        return True

    def update(self, detections, now):
        if self.mode == "middle":
            return self.middle.update(detections, now)
        if self.mode == "pickup":
            if self.target in "RGB":
                detections = [d for d in detections if d[0] == self.target]
            return self.pickup.update(detections, self.taken)
        return self.ring.update(detections, now)

    def encode(self, sample):
        return (
            "$P,%d,%d,%s,%d,%d,%d,%d,%d\n"
            % (
                self.session,
                self.phase,
                sample.color,
                sample.dx,
                sample.dy,
                sample.deg,
                int(sample.aligned),
                sample.state,
            )
        ).encode()
