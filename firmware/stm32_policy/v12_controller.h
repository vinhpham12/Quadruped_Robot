/* STM32F723 C99 Locomotion + Push-Recovery + Getup Controller for Quadruped V12.
 * Pure static float32 math (Hardware FPv5-SP FPU friendly, 0 malloc, <128 B stack).
 */
#ifndef V12_CONTROLLER_H
#define V12_CONTROLLER_H

#include <stdint.h>
#include "v12_policy_weights.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    V12_FR_SH = 0, V12_FR_HIP = 1, V12_FR_KNEE = 2,
    V12_FL_SH = 3, V12_FL_HIP = 4, V12_FL_KNEE = 5,
    V12_BR_SH = 6, V12_BR_HIP = 7, V12_BR_KNEE = 8,
    V12_BL_SH = 9, V12_BL_HIP = 10, V12_BL_KNEE = 11
} V12JointIndex;

typedef enum {
    V12_MODE_NORMAL = 0,
    V12_MODE_PUSH_RECOVERY = 1,
    V12_MODE_AUTO_GETUP = 2
} V12CtrlMode;

typedef struct {
    float lin_vel_b[3];   /* Body-frame velocity [vx, vy, vz] (m/s); zero if has_lin_vel == 0 */
    float ang_vel_b[3];   /* Body-frame IMU gyro [gx, gy, gz] (rad/s) */
    float proj_grav[3];   /* Unit gravity vector in body frame (upright flat = [0, 0, -1]) */
    float joint_pos[12];  /* Joint angles in URDF rad frame (ignored if has_joint_fb == 0) */
    float joint_vel[12];  /* Joint velocities in rad/s (ignored if has_joint_fb == 0) */
    uint8_t has_lin_vel;  /* 0 = no linear-velocity estimator (trained 14% blind), 1 = valid */
    uint8_t has_joint_fb; /* 0 = open-loop MG996R estimate from servo lag model, 1 = ADC/encoder valid */
} V12SensorInput;

typedef struct {
    int8_t dir[12];          /* Servo horn polarity (+1 or -1) mapping URDF +rad to +PWM us */
    uint16_t center_us[12];  /* Neutral pulse width at 0.0 rad (default 1500 us) */
    float us_per_rad[12];    /* 180-deg MG996R: 2000/pi = 636.62 us/rad; 270-deg: 424.41 us/rad */
    uint16_t min_us;         /* Safe lower PWM clamp (default 500 us) */
    uint16_t max_us;         /* Safe upper PWM clamp (default 2500 us) */
} V12ServoCalib;

typedef struct {
    float commands[3];        /* [vx (m/s), vy (m/s), wz (rad/s)] */
    float standup_progress;   /* 0.0 = folded rest (Q_REST), 1.0 = standing (Q_HOME / gait) */
    uint8_t rest_target;      /* 1 = crouch/stay at Q_REST, 0 = stand/walk */
    uint8_t climb_mode;       /* 1 = high paw lift (52mm) for stairs/ramps/rough terrain */
    uint8_t auto_getup;       /* 1 = switch to self-righting keyframes when body tilt > 52 deg */

    float gait_phase;
    int32_t recover_timer;
    int32_t recover_cooldown;
    int32_t fall_tick;
    uint8_t was_fallen;

    float prev_actions[V12_ACT_DIM];
    float ctrl_targets[V12_ACT_DIM];
    float est_joint_pos[V12_ACT_DIM];
    float est_joint_vel[V12_ACT_DIM];

    float last_lin_vel_b[3];
    float last_ang_vel_b[3];
    float last_proj_grav[3];

    /* Persistent scratch arrays keep STM32 function stack under ~128 bytes */
    float obs[V12_OBS_DIM];
    float h1[V12_H1_DIM];
    float h2[V12_H2_DIM];
} V12Controller;

/* Initialize controller safely in folded floor-rest pose (Q_REST). Call once on boot. */
void v12_ctrl_init(V12Controller *ctx);

/* Reset controller directly to upright standing home pose (Q_HOME). */
void v12_ctrl_reset_standing(V12Controller *ctx);

/* Set locomotion command and state switches (safe to call asynchronously at any rate). */
void v12_set_command(
    V12Controller *ctx,
    float vx_mps,
    float vy_mps,
    float wz_radps,
    uint8_t rest_mode,
    uint8_t climb_mode
);

/* Compute unit projected gravity vector from Euler roll/pitch (ZYX convention, radians). */
void v12_proj_gravity_from_rpy(float roll_rad, float pitch_rad, float out_gb[3]);

/* Compute unit projected gravity vector from unit quaternion [w, x, y, z]. */
void v12_proj_gravity_from_quat(float qw, float qx, float qy, float qz, float out_gb[3]);

/* Run one 50 Hz control step (dt = 0.02 s). Writes 12 joint target angles (rad).
 * Returns V12CtrlMode (V12_MODE_NORMAL / V12_MODE_PUSH_RECOVERY / V12_MODE_AUTO_GETUP).
 */
int v12_ctrl_step(
    V12Controller *ctx,
    const V12SensorInput *in,
    float out_q_target[V12_ACT_DIM]
);

/* Initialize MG996R calibration struct (default: 180-deg servos, 500..2500 us, center 1500). */
void v12_servo_calib_init(V12ServoCalib *cal);

/* Convert 12 target joint angles (rad) to clamped PWM pulse widths (microseconds). */
void v12_rad_to_pwm_us(
    const V12ServoCalib *cal,
    const float q_rad[V12_ACT_DIM],
    uint16_t out_pwm_us[V12_ACT_DIM]
);

/* Convert 12-bit analog pot ADC values (e.g. from STM32 DMA) into URDF joint angles (rad). */
void v12_adc_to_joint_rad(
    const V12ServoCalib *cal,
    const uint16_t adc_raw[V12_ACT_DIM],
    const float adc_zero[V12_ACT_DIM],
    const float adc_rad_per_lsb[V12_ACT_DIM],
    float out_q_rad[V12_ACT_DIM]
);

/* Utilities used by host cross-verification harness. */
uint32_t v12_ctrl_struct_size(void);
void v12_ctrl_debug_last_obs(
    const V12Controller *ctx,
    float out_obs[V12_OBS_DIM],
    float out_act[V12_ACT_DIM]
);

#ifdef __cplusplus
}
#endif

#endif /* V12_CONTROLLER_H */
