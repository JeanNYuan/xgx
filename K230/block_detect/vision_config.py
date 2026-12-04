"""Physical calibration and thresholds for the 320x240 block camera.

Do not tune the line camera or motor signs here. All offsets are measured in
this camera's pixels; Y_SIGN corrects the extension-axis direction once.
"""
WIDTH, HEIGHT = 320, 240
# Optical aim point: 30 pixels below the image midpoint, shared by control and overlay.
CENTER_X, CENTER_Y = 160, 150
FOCAL_PX = 260.0
Y_SIGN = -1
LAB_TH = {
    "R": [(20, 70, 20, 60, 5, 45)],
    "G": [(20, 70, -45, -12, 0, 50)],
    "B": [(20, 95, -20, 45, -70, -15)],
}
BLOCK_AREA_MIN = 2500
BLOCK_ASPECT_MIN, BLOCK_ASPECT_MAX = 0.7, 1.4
MIDDLE_FIRST_FRAMES = 5
MIDDLE_NEW_FRAMES = 1
MIDDLE_GAP_MS = 350
MIDDLE_BACKTRACK_PX = 80
MIDDLE_CENTER_BAND_PX = 30
ALIGN_X_PX, ALIGN_Y_PX = 6, 8
BLOCK_ALIGN_DEG_X100 = 300
RING_ALIGN_DEG_X100 = 200
RING_GRACE_MS = 1000
RING_AREA_MIN = 300
RING_MERGE_MARGIN = 9
RING_RADIUS_MIN, RING_RADIUS_MAX = 18, 50
RING_CORE_AREA = 80
UART_ID, UART_BAUD = 1, 115200
UART_TX_PIN, UART_RX_PIN = 9, 10
SEND_INTERVAL_MS = 20
DISPLAY_ENABLED = True
LOG_PATH = "/sdcard/vision_runtime.log"
PRINT_INTERVAL_MS = 0
