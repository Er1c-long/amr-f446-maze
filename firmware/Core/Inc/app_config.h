#ifndef APP_CONFIG_H
#define APP_CONFIG_H
/* Measure before motor enable. Distances in metres, heading radians CCW from +X. */
#ifndef PART1_MODE
#define PART1_MODE 0
#endif
#define MOTOR_ENABLE 1  /* ARM + timed TEST available for wheel commissioning. */
#define CALIBRATION_CONFIRMED 0
#define ADC_KEYS_ENABLE 0
#define POT_ENABLE 0
/* Measure the full circumscribed body radius, including protruding wheels. */
#define ROBOT_RADIUS_M .165f /* Bounds: front .08, rear .13, left/right .10 m. */
#define NAV_MARGIN_M .035f
#define MAZE_WALL_THICKNESS_M .005f /* Physical panel, centred on a course grid edge. */
#define NAV_BRAKE_MPS2 .30f
#define LIDAR_X_M .025f /* Measured forward of drive axle midpoint. */
#define LIDAR_Y_M 0.0f
#define LIDAR_YAW_RAD 3.14159265f /* Measured raw bins: 180 forward, 270 right. */
#define LIDAR_ANGLE_SIGN (-1.0f)
#define LIDAR_MAX_M 4.0f
/* Replace with the organiser's exit coordinates in the measured world frame. */
#define EXIT_X_M 2.8f
#define EXIT_Y_M 2.8f
#define ESTOP_ACTIVE_LEVEL GPIO_PIN_RESET
#define OLED_ENABLE 0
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
#define MAX_SPEED_MPS 0.28f  /* Shared straight-line cruise target for GOTO and autonomous navigation. */
#define NAV_OUTBOUND_MAX_MPS 1.05f
#define NAV_RETURN_MAX_MPS 0.84f
#define NAV_MANEUVER_MAX_MPS .48f
#define NAV_COMMAND_TIMEOUT_MS 350u
#define NAV_ARC_MAX_MPS 0.32f
#define NAV_TIGHT_ARC_MAX_MPS 0.16f
#define NAV_OUTBOUND_MAX_OMEGA 1.80f
#define MAX_OMEGA_RADPS 1.2f
#define STRAIGHT_TEST_MAX_OMEGA .6f
#define WHEEL_KP 1.2f
#define WHEEL_KI 1.2f
#define WHEEL_KD 0.0f
#define MOTOR_DUTY_LIMIT 1.00f
#define LEFT_MOTOR_TRIM 1.25f
#define RIGHT_MOTOR_TRIM 1.00f
#define WHEEL_SPEED_WINDOW_MS 50u
#define MOTOR_SLEW_PER_S 6.0f
#define MOTOR_RUN_DUTY 0.14f
#define MOTOR_KICK_MS 350u
#define MOTOR_KICK_DUTY 0.32f
/* PWM floors at the bridge, after individual motor trim. */
#define LOW_SPEED_ASSIST_DELAY_MS 150u
#define LOW_SPEED_ASSIST_FULL_MS 550u
#define LOW_SPEED_ASSIST_END_MS 850u
#define LOW_SPEED_ASSIST_INITIAL_DUTY .44f
#define LOW_SPEED_ASSIST_PEAK_DUTY .52f
#define HEADING_KP 2.0f
#define HEADING_KI 0.0f
#define HEADING_KD 0.05f
/* This car's C1 reports about 270 mm long at measured distances of 395-1000 mm. */
#define LIDAR_RANGE_BIAS_MM 270u
#define LIDAR_HALF 1250u
#define LIDAR_POOL 4u
#endif



