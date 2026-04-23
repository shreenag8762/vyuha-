#pragma once

// ── Drone identity ───────────────────────────────────────────────
#define DRONE_ID                1

// ── Motor GPIO (LiteWing confirmed) ─────────────────────────────
#define MOTOR_M1_GPIO           6       // front-right  CW
#define MOTOR_M2_GPIO           5       // front-left   CCW
#define MOTOR_M3_GPIO           3       // rear-left    CW
#define MOTOR_M4_GPIO           4       // rear-right   CCW

// ── LEDC PWM (coreless 720 via IRLML6344) ───────────────────────
#define PWM_FREQ_HZ             25000
#define PWM_RESOLUTION_BITS     10
#define PWM_MIN_DUTY            0
#define PWM_MAX_DUTY            720
#define PWM_IDLE_DUTY           0
#define PWM_MIN_THROTTLE        100

#define LEDC_TIMER              LEDC_TIMER_0
#define LEDC_MODE               LEDC_LOW_SPEED_MODE
#define LEDC_CH_M1              LEDC_CHANNEL_0
#define LEDC_CH_M2              LEDC_CHANNEL_1
#define LEDC_CH_M3              LEDC_CHANNEL_2
#define LEDC_CH_M4              LEDC_CHANNEL_3

// ── IMU (LiteWing confirmed) ─────────────────────────────────────
#define IMU_I2C_PORT            I2C_NUM_0
#define IMU_SDA_GPIO            11
#define IMU_SCL_GPIO            10
#define IMU_I2C_FREQ_HZ         400000
#define IMU_MPU6050_ADDR        0x68

#define MPU_REG_PWR_MGMT_1      0x6B
#define MPU_REG_SMPLRT_DIV      0x19
#define MPU_REG_CONFIG          0x1A
#define MPU_REG_GYRO_CONFIG     0x1B
#define MPU_REG_ACCEL_CONFIG    0x1C
#define MPU_REG_ACCEL_XOUT_H    0x3B
#define MPU_REG_WHO_AM_I        0x75

#define GYRO_SCALE_FACTOR       65.5f   // ±500 deg/s → LSB per deg/s
#define ACCEL_SCALE_FACTOR      16384.0f // ±2g

// ── Mahony AHRS (extracted from LiteWing stock binary) ───────────
#define MAHONY_KP               0.5f
#define MAHONY_KI               0.0f

// ── IMU mounting offsets (update from flat serial reading) ────────
// Formula: new_offset = current_offset - flat_reading
// vyuha_config.h — change to:
#define IMU_ROLL_OFFSET   0.0f
#define IMU_PITCH_OFFSET  0.0f
#define IMU_ROLL_RATE_OFFSET   0.0f
#define IMU_PITCH_RATE_OFFSET  0.0f
#define IMU_YAW_RATE_OFFSET    0.0f

// ── PID timing ───────────────────────────────────────────────────
#define PID_INNER_HZ            1000
#define PID_OUTER_HZ            200
#define PID_INNER_DT            0.001f
#define PID_OUTER_DT            0.005f

// ── PID gains (scaled for 0-900 duty range) ──────────────────────
// Inner rate: 100 deg/s error × Kp=2.0 = 200 duty correction
#define PID_RATE_ROLL_KP        2.0f
#define PID_RATE_ROLL_KI        0.1f
#define PID_RATE_ROLL_KD        0.0f
#define PID_RATE_PITCH_KP       2.0f
#define PID_RATE_PITCH_KI       0.1f
#define PID_RATE_PITCH_KD       0.0f
#define PID_RATE_YAW_KP         3.0f
#define PID_RATE_YAW_KI         0.0f
#define PID_RATE_YAW_KD         0.0f
// Outer angle: 10 deg error × Kp=10 = 100 deg/s rate target
#define PID_ANGLE_ROLL_KP      10.0f
#define PID_ANGLE_ROLL_KI       0.0f
#define PID_ANGLE_ROLL_KD       0.0f
#define PID_ANGLE_PITCH_KP     10.0f
#define PID_ANGLE_PITCH_KI      0.0f
#define PID_ANGLE_PITCH_KD      0.0f
#define PID_OUTPUT_LIMIT       400.0f
#define PID_INTEGRAL_LIMIT      50.0f
#define PID_RATE_SP_LIMIT       150.0f  // max deg/s from outer loop

// ── Safety ───────────────────────────────────────────────────────
#define GS_HEARTBEAT_TIMEOUT_MS 2000
#define BATT_ADC_GPIO           2
#define BATT_LOW_MV             3300

// ── ESP-NOW ──────────────────────────────────────────────────────
#define ESPNOW_CHANNEL          1

// ── FreeRTOS tasks ───────────────────────────────────────────────
#define TASK_CORE_REALTIME      1
#define TASK_CORE_COMMS         0
#define TASK_PRIO_IMU           10
#define TASK_PRIO_PID           9
#define TASK_PRIO_ESPNOW        7
#define TASK_PRIO_FSM           6
#define TASK_PRIO_DEBUG         1
#define TASK_STACK_IMU          4096
#define TASK_STACK_PID          4096
#define TASK_STACK_ESPNOW       4096
#define TASK_STACK_FSM          2048
#define TASK_STACK_DEBUG        2048
