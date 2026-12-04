#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Mechanical calibration remains in chassis.h and robot_pose.h. These are
 * workflow/vision parameters only; change one stage without editing others. */
#ifndef ROBOT_AUTO_START
#define ROBOT_AUTO_START 1
#endif
#define ROBOT_BOOT_WAIT_MS 5000U
#define ROBOT_APPROACH_MM_S 120.0f
#define ROBOT_CRUISE_MM_S 360.0f
#define PICKUP_STEP_GAP_MS 2000U /* Dwell after each completed mechanism action. */
#define PICKUP_STEP_TIMEOUT_MS 15000U
#define PICKUP_DOWN_PULSES 51000
#define PICKUP_CARRY_PULSES 2000
#define PICKUP_PULSES_PER_REV 3200.0f
#define PICKUP_BOOT_GIMBAL_RAD (-1.63f)
#define PICKUP_TRAY_GIMBAL_RAD (-4.2f)
#define PICKUP_TRAY_GIMBAL_SPEED_RAD_S 2U
#define PICKUP_TRAY_EXTENSION_PULSES (-2100)
#define ROBOT_VISION_READY_FRAMES 3U
#define ROBOT_VISION_READY_MS 300U
#define ROBOT_VISION_TIMEOUT_MS 500U
#define ROBOT_LINE_TIMEOUT_MS 2000U
#define ROBOT_HOST_TIMEOUT_MS 2000U
#define ROBOT_VISION_RETRY_MS 500U

#define ALIGN_DX_PX 6
#define ALIGN_DY_PX 8
#define ALIGN_BLOCK_DEG_X100 300
#define ALIGN_RING_DEG_X100 200
#define ALIGN_BLOCK_FRAMES 3U
#define ALIGN_RING_FRAMES 4U
#define ALIGN_FORWARD_GAIN 0.8f
#define ALIGN_FORWARD_MAX_MM_S 80.0f
#define ALIGN_GANTRY_GAIN 2
#define ALIGN_GANTRY_MAX_PULSES 400
#define ALIGN_GANTRY_RPM 60
#define ALIGN_GANTRY_GAP_MS 200U

/* Line PID tuning; camera sends pixels, this controller sends rad/s. */
#define STREAM_TIMEOUT_MS 400U /* 放宽到 400ms：单帧抖动不再误判断流，车保持上一帧速度继续走 */
#define STALL_STOP_MS 2000U    /* 连续 2s 无有效帧才真停车，避免失控 */
#define RUN_RETRY_MS 500U
#define LINE_SPEED_MM_S ROBOT_CRUISE_MM_S /* 前进速度 360 mm/s（实测极限，400/500偏快） */

/* Normalize the pixel error to +/-1. The output is yaw rate in rad/s. */
#define ERROR_PX_NORM 320.0f
#define OMEGA_MAX 1.8f
#define LINE_FOLLOW_KP 1.8f
#define LINE_FOLLOW_KI 0.0f   /* Enable after tuning P and D on the car. */
#define LINE_FOLLOW_KD 0.018f /* 0.9 per sample at the nominal 20 ms period. */
#define NOMINAL_SAMPLE_S 0.020f
#define OMEGA_FILTER_S 0.037f /* Gives alpha about 0.35 at 20 ms. */

#endif
