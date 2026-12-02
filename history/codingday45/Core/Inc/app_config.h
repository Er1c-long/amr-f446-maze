#ifndef APP_CONFIG_H
#define APP_CONFIG_H
/* Measure before motor enable. Distances in metres, heading radians CCW from +X. */
#ifndef PART1_MODE
#define PART1_MODE 0
#endif
#ifndef MOTOR_ENABLE
#define MOTOR_ENABLE 1
#endif
#define ESTOP_ACTIVE_LEVEL GPIO_PIN_RESET
#define OLED_ENABLE 1
#define WHEEL_RADIUS_M 0.0325f
#define WHEEL_BASE_M 0.145f
#define ENCODER_COUNTS_PER_REV 385.0f  /* Effective scale from the measured 0.50 m push. */
#define LEFT_ENCODER_SIGN -1
#define RIGHT_ENCODER_SIGN 1
#define LEFT_MOTOR_SIGN -1
#define RIGHT_MOTOR_SIGN 1
#define GYRO_Z_SIGN 1.0f
#define MPU_ADDR (0x68u << 1)
#define OLED_ADDR (0x3Cu << 1)
#define WAYPOINT_STEP_M 0.10f
#define POSITION_TOL_M 0.035f
#define MIN_SPEED_MPS 0.09f
#define MAX_SPEED_MPS 0.28f
#define USE_SPEED_POT 0
#define CRUISE_SPEED_MPS MAX_SPEED_MPS
#define TRACK_LOOKAHEAD_M .30f
#define MOTOR_DUTY_LIMIT 1.00f
#define LEFT_MOTOR_TRIM 1.25f
#define RIGHT_MOTOR_TRIM 1.00f
#define WHEEL_KP 1.2f
#define WHEEL_KI 1.2f
#define WHEEL_KD 0.0f
#define WHEEL_SPEED_WINDOW_MS 50u
#define MOTOR_SLEW_PER_S 6.0f
#define MOTOR_RUN_DUTY 0.14f
#define MOTOR_KICK_MS 350u
#define MOTOR_KICK_DUTY 0.32f
#define HEADING_KP 2.0f
#define HEADING_KI 0.0f
#define HEADING_KD 0.05f
/* This car's C1 reports about 270 mm long at measured distances of 395-1000 mm. */
#define LIDAR_RANGE_BIAS_MM 270u
#define LIDAR_HALF 1250u
#define LIDAR_POOL 4u
#endif



