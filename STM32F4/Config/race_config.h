#ifndef RACE_CONFIG_H
#define RACE_CONFIG_H

#define RACE_DEFAULT_START_ZONE     1U
#define RACE_FIELD_SIZE_M           2.400f
#define RACE_START_CENTER_M         0.150f
#define RACE_QR_FROM_BOTTOM_M       1.200f
#define RACE_CENTER_FROM_WALL_M     0.275f
#define RACE_MATERIAL_APPROACH_X_M  2.000f
#define RACE_MATERIAL_CORRIDOR_Y_M  0.550f
#define RACE_MATERIAL_CENTER_Y_M    1.200f
#define RACE_ZONE1_HEADING_RAD      0.0f
#define RACE_ZONE2_HEADING_RAD      0.0f
#define RACE_MOVE_SPEED_MPS         0.20f
#define RACE_TURN_SPEED_RADPS       0.50f
#define RACE_POSITION_TOL_M         0.015f
#define RACE_YAW_TOL_RAD            0.035f
#define RACE_STILL_SPEED_MPS        0.02f
#define RACE_STILL_OMEGA_RADPS      0.05f
#define RACE_ARRIVAL_HOLD_MS         200U
#define RACE_SETTLE_MS              400U
#define RACE_MOVE_TIMEOUT_MS        12000U
#define RACE_SCAN_TIMEOUT_MS        8000U
#define RACE_MATERIAL_TIMEOUT_MS    12000U
#define RACE_PICK_ENABLE            1U
#define RACE_KEY_DEBOUNCE_MS        20U
#define RACE_KEY_LONG_MS            700U
#ifndef RACE_PICK_DIRECT_KEY_TEST
#define RACE_PICK_DIRECT_KEY_TEST   0U
#endif
/* TODO_CALIBRATION: never authorize unmeasured field routes or arm poses. */
#ifndef RACE_MISSION_CALIBRATED
#define RACE_MISSION_CALIBRATED      0U
#endif
#define RACE_PICK_TURNTABLE_ENABLE  1U
#define RACE_PICK_TURNTABLE_ONLY    0U
#define RACE_PICK_ROTATE_HOME_DEG  0.0f
#define RACE_PICK_ROTATE_PLACE_DEG 180.0f
#define RACE_PICK_GRIPPER_OPEN_DEG 0.0f
#define RACE_PICK_GRIPPER_PRECLOSE_DEG 110.0f
#define RACE_PICK_GRIPPER_CLOSE_DEG 140.0f
#define RACE_PICK_LIFT_PULSES_PER_12MM 800.0f
#define RACE_PICK_LIFT_MICROSTEP      4U
#define RACE_PICK_LIFT_GRAB_HEIGHT_MM 24.0f
#define RACE_PICK_LIFT_APPROACH_HEIGHT_MM 80.0f
#define RACE_PICK_FORWARD_RAISE_MM 170.0f
#define RACE_PICK_REVERSE_RAISE_MM 175.0f
#define RACE_PICK_LIFT_REGRIP_HEIGHT_MM 141.0f
#define RACE_PICK_ROTATE_TRIGGER_STEPS 4000U
#define RACE_PICK_REVERSE_ROTATE_TRIGGER_STEPS 5000U
#define RACE_PICK_REVERSE_HOME_ROTATE_TRIGGER_STEPS 1000U
#define RACE_PICK_FORWARD_CYCLES     3U
#define RACE_PICK_TURNTABLE_SERVO_SPEED_DPS 60.0f
#define RACE_PICK_TURNTABLE_SERVO_ACCEL_DPS2 120.0f
#define RACE_PICK_REVERSE_TURNTABLE_ANGLE_DEG 0.0f
#define RACE_PICK_LIFT_UP_SIGN (-1)
#define RACE_PICK_LIFT_APPROACH_STEPS (5333 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_LIFT_DROP_TO_GRAB_STEPS (3733 * (-RACE_PICK_LIFT_UP_SIGN))
#define RACE_PICK_FORWARD_TO_170_STEPS (9733 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_FORWARD_RESET_LIFT_STEPS (11333 * (-RACE_PICK_LIFT_UP_SIGN))
#define RACE_PICK_REVERSE_TO_175_STEPS (11667 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_REVERSE_TO_141_STEPS (2267 * (-RACE_PICK_LIFT_UP_SIGN))
#define RACE_PICK_REVERSE_TO_175_AFTER_CLOSE_STEPS (2267 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_REVERSE_TO_GROUND_STEPS (-10067 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_REVERSE_RESET_LIFT_STEPS (-1600 * RACE_PICK_LIFT_UP_SIGN)
#define RACE_PICK_LIFT_FREQUENCY_HZ 5000U
#define RACE_PICK_LIFT_ACCEL_RPMS  750.0f
#define RACE_PICK_ROTATE_SPEED_DPS 127.764f
#define RACE_PICK_ROTATE_ACCEL_DPS2 191.646f
#define RACE_PICK_GRIPPER_SPEED_DPS 720.0f
#define RACE_PICK_GRIPPER_ACCEL_DPS2 1000.0f
#define RACE_PICK_LIFT_BEFORE_ROTATE_DONE_MS 1000U
#define RACE_PICK_SERVO_TIMEOUT_MS 10000U
#define RACE_PICK_LIFT_TIMEOUT_MS 60000U
#define RACE_PICK_SETTLE_MS 500U
#define RACE_PICK_DIRECTION_SETTLE_MS 30U
#define RACE_IMU_STALE_MS           250U
#define RACE_WARMUP_MS              18000U
/* Competition inactivity guard. Arm progress is an open-loop estimate,
 * not proof of physical movement or a substitute for referee timing. */
#define RACE_NO_PROGRESS_TIMEOUT_MS 15000U
#define RACE_PROGRESS_DIST_M        0.002f
#define RACE_PROGRESS_YAW_RAD       0.020f
#define RACE_PROGRESS_SERVO_DEG      0.5f
#define RACE_SLIP_STOP_HOLD_MS       500U

/* Field coordinates: lower-left origin, +X right, +Y up, CCW radians.
 * TODO_CALIBRATION: measured complete non-arm footprint and start heading.
 * Candidate lane/dock values are NOT validated for the real chassis. */
/* Distances from odometry reference to actual non-arm envelope in body axes. */
#define RACE_BODY_FRONT_M           0.0f
#define RACE_BODY_REAR_M            0.0f
#define RACE_BODY_LEFT_M            0.0f
#define RACE_BODY_RIGHT_M           0.0f
#define RACE_BODY_LENGTH_M          (RACE_BODY_FRONT_M + RACE_BODY_REAR_M)
#define RACE_BODY_WIDTH_M           (RACE_BODY_LEFT_M + RACE_BODY_RIGHT_M)
/* Reference point, not necessarily geometric centre of the vehicle. */
#define RACE_ZONE1_START_X_M        (RACE_FIELD_SIZE_M - RACE_START_CENTER_M)
#define RACE_ZONE1_START_Y_M        (RACE_FIELD_SIZE_M - RACE_START_CENTER_M)
#define RACE_ZONE2_START_X_M        (RACE_FIELD_SIZE_M - RACE_START_CENTER_M)
#define RACE_ZONE2_START_Y_M        RACE_START_CENTER_M
#define RACE_FIELD_MARGIN_M         0.020f
#define RACE_FIELD_LANE_M           0.350f
#define RACE_FIELD_BYPASS_M         0.425f
#define RACE_FIELD_CRUISE_YAW_RAD    0.0f
#define RACE_FIELD_QR_YAW_RAD        0.0f
#define RACE_FIELD_RAW_YAW_RAD       1.5707963f
#define RACE_FIELD_ROUGH_YAW_RAD    -1.5707963f
#define RACE_FIELD_STORE_YAW_RAD     3.1415927f
#define RACE_QR_SEARCH_OFFSET_M      0.100f
#define RACE_QR_SEARCH_DWELL_MS      2500U
#define RACE_SEARCH_SPEED_MPS        0.060f
#define RACE_DOCK_DECEL_DIST_M        0.120f
#define RACE_LOCAL_POSITION_TOL_M     0.003f
#define RACE_LOCAL_SEARCH_LIMIT_M    0.200f
#define RACE_LOCAL_SEARCH_STEP_M     0.050f
#define RACE_LOCAL_SEARCH_MAX_STEPS  8U

/* TODO_CALIBRATION: open-loop lift zero is manually established.
 * These offsets are signed steps from zero at repeatable camera poses.
 * Tray clearance must be measured before enabling mission motion. */
#define RACE_QR_VIEW_LIFT_STEPS      0
#define RACE_FIELD_VIEW_LIFT_STEPS   0
#define RACE_TRAY_VIEW_LIFT_STEPS    0
#define RACE_STACK_EXTRA_STEPS       0U
#define RACE_OBS_WAIT_MS             12000U
#define RACE_OBS_RETRY_MS            500U
#define RACE_SEARCH_DWELL_MS         3500U
#define RACE_ALIGN_MAX_CORRECTIONS   12U
#define RACE_RAW_TARGET_U            160.0f
#define RACE_RAW_TARGET_V            190.0f
#define RACE_RING_TARGET_U           160.0f
#define RACE_RING_TARGET_V           120.0f
#define RACE_MATERIAL_TARGET_U       160.0f
#define RACE_MATERIAL_TARGET_V       120.0f
#define RACE_STACK_TARGET_U          160.0f
#define RACE_STACK_TARGET_V          120.0f
#define RACE_ALIGN_TOL_PX            8.0f
#define RACE_VERIFY_TOL_PX           12.0f
/* Calibrate the largest safe off-centre placement for all supported stations.
 * Zero disables reduced-precision continuation. */
#define RACE_RECOVERABLE_RADIUS_PX   0.0f
/* Image pixel change per body-frame metre, at the field view pose.
 * Raw slot and material-top planes differ from the ground ring plane. */
#define RACE_RAW_J00                 0.0f
#define RACE_RAW_J01                 0.0f
#define RACE_RAW_J10                 0.0f
#define RACE_RAW_J11                 0.0f
#define RACE_MATERIAL_J00            0.0f
#define RACE_MATERIAL_J01            0.0f
#define RACE_MATERIAL_J10            0.0f
#define RACE_MATERIAL_J11            0.0f

/* Ring alignment calibration. Keep the matrix invalid until it is measured
 * on the actual camera and chassis; invalid calibration never moves the car. */
#define RACE_RING_J00_PX_PER_M      0.0f
#define RACE_RING_J01_PX_PER_M      0.0f
#define RACE_RING_J10_PX_PER_M      0.0f
#define RACE_RING_J11_PX_PER_M      0.0f
#define RACE_RING_GAIN              0.35f
#define RACE_RING_MAX_STEP_M        0.050f
#define RACE_RING_MIN_STEP_M        0.003f
#define RACE_RING_MAX_SPEED_MPS     0.120f
#define RACE_RING_MAX_OMEGA_RADPS   0.350f

#endif
