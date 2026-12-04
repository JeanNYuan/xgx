"""Calibrated image-to-detections adapter. No session, UART, display or motor state."""

try:
    from . import vision_config as C
except ImportError:
    import vision_config as C


def detect_blocks(img):
    """One scan per color. Preserve the calibrated area/aspect thresholds."""
    detections = []
    for color in "RGB":
        best = None
        for blob in img.find_blobs(
            C.LAB_TH[color], area_threshold=C.BLOCK_AREA_MIN, merge=True, margin=20
        ):
            aspect = blob.w() / max(blob.h(), 1)
            if C.BLOCK_ASPECT_MIN <= aspect <= C.BLOCK_ASPECT_MAX:
                if best is None or blob.pixels() > best.pixels():
                    best = blob
        if best is not None:
            detections.append((color, best.cx(), best.cy(), best.rect()))
    return detections


def detect_rings(img, color):
    """Prefer hollow rings; preserve the proven moving-ring color fallback.

    Dashed rings seen while driving may be cropped or blurred into arcs and
    fail the radius/aspect/core gates. The ring phase already selects the
    target color; its tracker owns the pickup-departure grace period.
    """
    detections = []
    if color not in ("R", "G", "B"):
        return detections
    blobs = img.find_blobs(
        C.LAB_TH[color], area_threshold=C.RING_AREA_MIN, merge=True, margin=C.RING_MERGE_MARGIN
    )
    for blob in blobs:
        radius = max(blob.w(), blob.h()) / 2
        aspect = blob.w() / max(blob.h(), 1)
        if not C.RING_RADIUS_MIN <= radius <= C.RING_RADIUS_MAX or not 0.72 <= aspect <= 1.38:
            continue
        cx, cy = blob.x() + blob.w() // 2, blob.y() + blob.h() // 2
        core = img.find_blobs(
            C.LAB_TH[color],
            area_threshold=C.RING_CORE_AREA,
            roi=(max(cx - 8, 0), max(cy - 8, 0), 16, 16),
            merge=True,
        )
        if not core:
            detections.append((color, cx, cy, blob.rect()))
    if not detections and blobs:
        # Same fallback as the original stage_ring/find_color_loose path.
        best = max(blobs, key=lambda blob: blob.pixels())
        detections.append((color, best.cx(), best.cy(), best.rect()))
    return detections
