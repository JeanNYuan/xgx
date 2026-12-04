"""Camera-independent line perception; no LVGL, UART or motor imports.

The scan kernel keeps the calibrated three rows and widest-run weighting.
One tracker owns Otsu smoothing, jump rejection and the six-frame coast window.
"""

try:
    from .line_config import *
except ImportError:
    from line_config import *


def get_img_info(img):
    shape = img.shape
    if len(shape) == 3 and shape[0] == 3:
        cam_h = shape[1]
        cam_w = shape[2]
        layout = 0
        return (cam_w, cam_h, layout)
    if len(shape) == 3 and shape[2] == 3:
        cam_h = shape[0]
        cam_w = shape[1]
        layout = 1
        return (cam_w, cam_h, layout)
    return (FRAME_SIZE[0], FRAME_SIZE[1], 0)


def scale_roi(roi, sx, sy):
    x, y, w, h = roi
    return (int(x * sx), int(y * sy), int(w * sx), int(h * sy))


def limit_roi(roi, cam_w, cam_h):
    x, y, w, h = roi
    if x < 0:
        x = 0
    if y < 0:
        y = 0
    if x >= cam_w:
        x = cam_w - 1
    if y >= cam_h:
        y = cam_h - 1
    if x + w > cam_w:
        w = cam_w - x
    if y + h > cam_h:
        h = cam_h - y
    if w < 1:
        w = 1
    if h < 1:
        h = 1
    return (x, y, w, h)


def get_vertical_line_position_from_gray(img, roi, layout, threshold=BLACK_GRAY_THRESHOLD):
    x, y, w, h = roi
    scan_ys = [y + h * 2 // 3, y + h * 3 // 4, y + h * 7 // 8]
    center_sum = 0
    weight_sum = 0
    x_end = x + w
    if layout == 0:
        for yy in scan_ys:
            in_run = False
            run_start = 0
            run_count = 0
            best_start = 0
            best_count = 0
            for xx in range(x, x_end, SCAN_X_STEP):
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])
                gray = r + (g << 1) + b >> 2
                if gray < threshold:
                    if not in_run:
                        in_run = True
                        run_start = xx
                        run_count = 1
                    else:
                        run_count += 1
                else:
                    if in_run:
                        if run_count > best_count:
                            best_count = run_count
                            best_start = run_start
                    in_run = False
                    run_count = 0
            if in_run:
                if run_count > best_count:
                    best_count = run_count
                    best_start = run_start
            if best_count >= MIN_LINE_POINTS:
                center_x = best_start + best_count * SCAN_X_STEP // 2
                center_sum += center_x * best_count
                weight_sum += best_count
    else:
        for yy in scan_ys:
            in_run = False
            run_start = 0
            run_count = 0
            best_start = 0
            best_count = 0
            for xx in range(x, x_end, SCAN_X_STEP):
                r = int(img[yy, xx, 0])
                g = int(img[yy, xx, 1])
                b = int(img[yy, xx, 2])
                gray = r + (g << 1) + b >> 2
                if gray < threshold:
                    if not in_run:
                        in_run = True
                        run_start = xx
                        run_count = 1
                    else:
                        run_count += 1
                else:
                    if in_run:
                        if run_count > best_count:
                            best_count = run_count
                            best_start = run_start
                    in_run = False
                    run_count = 0
            if in_run:
                if run_count > best_count:
                    best_count = run_count
                    best_start = run_start
            if best_count >= MIN_LINE_POINTS:
                center_x = best_start + best_count * SCAN_X_STEP // 2
                center_sum += center_x * best_count
                weight_sum += best_count
    if weight_sum <= 0:
        return None
    return center_sum // weight_sum


def compute_otsu_threshold(img, roi, layout):
    """Sample the existing ROI and maximize between-class variance."""
    x, y, w, h = roi
    hist = [0] * 256
    n = 0
    image_width, image_height = img.width(), img.height()
    for yy in range(y, y + h, OTSU_STEP):
        if yy >= image_height:
            break
        for xx in range(x, x + w, OTSU_STEP):
            if xx >= image_width:
                break
            if layout == 0:
                r = int(img[0, yy, xx])
                g = int(img[1, yy, xx])
                b = int(img[2, yy, xx])
                gray = r + (g << 1) + b >> 2
            else:
                r = int(img[yy, xx, 0])
                g = int(img[yy, xx, 1])
                b = int(img[yy, xx, 2])
                gray = (r + (g << 1) + b) >> 2
            hist[gray] += 1
            n += 1
    if n == 0:
        return GRAY_THRESH
    sum_all = 0
    for i in range(256):
        sum_all += i * hist[i]
    sum_b = 0
    w_b = 0
    best_var = -1
    thr = GRAY_THRESH
    for i in range(256):
        w_b += hist[i]
        if w_b == 0:
            continue
        w_f = n - w_b
        if w_f == 0:
            break
        sum_b += i * hist[i]
        m_b = sum_b / w_b
        m_f = (sum_all - sum_b) / w_f
        d = m_b - m_f
        var = w_b * w_f * d * d
        if var > best_var:
            best_var = var
            thr = i
    return thr


class LineTracker:
    def __init__(self):
        self.threshold = BLACK_GRAY_THRESHOLD
        self.otsu_count = 0
        self.otsu_threshold = None
        self.adaptive_supported = None
        self.last_x = None
        self.reacquire_count = 0
        self.reacquire_candidate = None
        self.coast_frames = 0
        self.geometry = None
        self.roi = None

    def update_threshold(self, img, layout):
        self.otsu_count += 1
        if self.adaptive_supported is None:
            self.adaptive_supported = callable(getattr(img, "width", None)) and callable(
                getattr(img, "height", None)
            )
        if not self.adaptive_supported:
            # The headless pipeline supplies an ndarray. The uploaded code
            # catches its missing width()/height() on EVERY frame and uses 60.
            # Keep that actual behavior without paying for repeated exceptions.
            self.threshold = GRAY_THRESH
            return
        if self.otsu_threshold is not None and self.otsu_count % OTSU_INTERVAL:
            return
        try:
            threshold = compute_otsu_threshold(img, OTSU_SAMPLE_ROI, layout)
            self.otsu_threshold = (
                threshold
                if self.otsu_threshold is None
                else int(0.7 * self.otsu_threshold + 0.3 * threshold)
            )
            self.threshold = self.otsu_threshold
        except Exception:
            if self.otsu_threshold is None:
                self.threshold = GRAY_THRESH

    def update(self, img, width, height, layout):
        geometry = (width, height)
        if geometry != self.geometry:
            self.geometry = geometry
            self.roi = limit_roi(
                scale_roi(LINE_ROI_BASE, width / BASE_WIDTH, height / BASE_HEIGHT), width, height
            )
        self.update_threshold(img, layout)
        line_x = get_vertical_line_position_from_gray(img, self.roi, layout, self.threshold)
        line_x = self.filter_position(line_x)
        scale = width / BASE_WIDTH
        error = None if line_x is None else int((line_x - CALIB_CENTER_BASE * scale) / scale)
        return {"line_x": line_x, "error": error, "place": int(line_x is None)}

    def filter_position(self, line_x):
        """Preserve the original acquisition, jump and missing-frame behavior."""
        if line_x is None:
            self.reacquire_count = 0
            self.reacquire_candidate = None
            self.coast_frames += 1
            if self.last_x is not None and self.coast_frames <= LINE_COAST_MAX_FRAMES:
                return self.last_x
            self.last_x = None
            return None
        self.coast_frames = 0
        if self.last_x is not None and abs(line_x - self.last_x) <= MAX_LINE_JUMP_PX:
            self.last_x = line_x
            self.reacquire_count = 0
            self.reacquire_candidate = None
            return line_x
        if (
            self.reacquire_candidate is not None
            and abs(line_x - self.reacquire_candidate) <= MAX_LINE_JUMP_PX // 2
        ):
            self.reacquire_count += 1
        else:
            self.reacquire_count = 1
        self.reacquire_candidate = line_x
        if self.reacquire_count >= LINE_REACQUIRE_FRAMES:
            self.last_x = line_x
            self.reacquire_count = 0
            self.reacquire_candidate = None
            return line_x
        return self.last_x
