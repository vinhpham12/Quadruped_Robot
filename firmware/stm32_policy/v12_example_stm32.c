/* Minimal STM32F723 (HAL / CubeIDE) integration template for Quadruped V12 50 Hz RL Controller.
 * Copy the relevant blocks into firmware/low_control/Core/Src/main.c inside USER CODE sections.
 *
 * Timer setup requirements in STM32CubeMX (.ioc):
 *   - Configure 12 PWM channels across TIM1/TIM2/TIM3/TIM4 (e.g. 1 MHz counter clock, ARR = 19999 -> 50 Hz).
 *   - Enable Hardware FPU in Project Properties -> C/C++ Build -> Settings -> MCU/MPU Settings:
 *       Floating-point unit: FPv5-SP-D16, Float ABI: Hard (-mfloat-abi=hard -mfpu=fpv5-sp-d16), -O2.
 *   - Note: StackSize in low_control.ioc is 0x400 (1 KB). Keep V12Controller & V12ServoCalib global/static!
 */
#include "v12_controller.h"

#ifdef STM32F723xx
#include "main.h"
#endif

/* Keep large buffers in static SRAM (.bss), NOT on STM32 stack */
static V12Controller g_v12_ctrl;
static V12ServoCalib g_v12_calib;
static V12SensorInput g_v12_in;
static float g_q_target[12];
static uint16_t g_pwm_us[12];

/* User-provided board glue functions (wire to your IMU + TIM PWM compare registers) */
static void board_read_imu_rpy_gyro(float *roll_rad, float *pitch_rad, float gyro_b_radps[3]) {
    /* Replace with MPU6050 / BNO085 / ICM42688 driver read:
     *   gyro_b_radps[0] = +X roll rate (rad/s, right-hand rule forward)
     *   gyro_b_radps[1] = +Y pitch rate (rad/s, left)
     *   gyro_b_radps[2] = +Z yaw rate (rad/s, up)
     */
    *roll_rad = 0.0f;
    *pitch_rad = 0.0f;
    gyro_b_radps[0] = 0.0f;
    gyro_b_radps[1] = 0.0f;
    gyro_b_radps[2] = 0.0f;
}

static void board_write_12_servos_pwm(const uint16_t pwm_us[12]) {
    /* Map pwm_us[0..11] -> [FR_SH, FR_HIP, FR_KNEE, FL_SH, FL_HIP, FL_KNEE,
     *                       BR_SH, BR_HIP, BR_KNEE, BL_SH, BL_HIP, BL_KNEE]
     * Example (1 MHz timer tick, ARR = 19999 for 50 Hz):
     *   __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_us[V12_FR_SH]);
     *   ...
     */
    (void)pwm_us;
}

void quadruped_v12_setup(void) {
    v12_ctrl_init(&g_v12_ctrl);
    v12_servo_calib_init(&g_v12_calib);

    /* Calibrate physical horn direction (+1/-1) and 0-rad trim (center_us) on bench BEFORE floor test! */
    /* Example:
     *   g_v12_calib.dir[V12_FL_HIP] = -1;
     *   g_v12_calib.center_us[V12_FR_KNEE] = 1520U;
     *   For 270-deg MG996R servos, set g_v12_calib.us_per_rad[i] = 424.413f;
     */

    /* Stand up cleanly on command (rest_mode=0 -> smooth 65-step = 1.3s rise from Q_REST to Q_HOME) */
    v12_set_command(&g_v12_ctrl, 0.0f, 0.0f, 0.0f, 0U, 0U);
}

/* Call strictly every 20 ms (50 Hz) from a hardware timer interrupt flag or main loop */
void quadruped_v12_loop_20ms(float cmd_vx, float cmd_vy, float cmd_wz, uint8_t rest_mode, uint8_t climb_mode) {
    float roll_rad = 0.0f, pitch_rad = 0.0f;
    board_read_imu_rpy_gyro(&roll_rad, &pitch_rad, g_v12_in.ang_vel_b);
    v12_proj_gravity_from_rpy(roll_rad, pitch_rad, g_v12_in.proj_grav);

    /* Tested & verified: works without linear-velocity sensor (has_lin_vel=0) and even without
     * analog servo potentiometers (has_joint_fb=0). If servo pot ADC is wired, populate
     * g_v12_in.joint_pos / joint_vel via v12_adc_to_joint_rad() and set has_joint_fb = 1.
     */
    g_v12_in.has_lin_vel = 0U;
    g_v12_in.has_joint_fb = 0U;

    v12_set_command(&g_v12_ctrl, cmd_vx, cmd_vy, cmd_wz, rest_mode, climb_mode);
    v12_ctrl_step(&g_v12_ctrl, &g_v12_in, g_q_target);
    v12_rad_to_pwm_us(&g_v12_calib, g_q_target, g_pwm_us);
    board_write_12_servos_pwm(g_pwm_us);
}
