/**
 * @file    stm32f4xx_lqr.h
 * @author  Nguyen Hai Nam
 * @brief   Unified 7-State MIMO Linear Quadratic Integral & Yaw Steering (LQR) Controller
 *          for Two-Wheeled Self-Balancing Robot.
 *
 * @note    Augmented State Vector (7x1):
 *          x = [p, p_dot, theta, theta_dot, int_p, delta, delta_dot]^T
 *
 *          1. Longitudinal / Balance Subsystem (5 states -> u1 = Va = (V_L + V_R)/2):
 *             - p:         Chassis linear position (x_L + x_R)/2 (meters)
 *             - p_dot:     Chassis linear velocity (v_L + v_R)/2 (m/s)
 *             - theta:     Tilt/pitch angle relative to upright vertical (radians)
 *             - theta_dot: Tilt/pitch angular velocity (rad/s)
 *             - int_p:     Integrated position error: int(p - pos_ref) dt (m*s)
 *
 *             Longitudinal Control Law:
 *             Va = - [ K1*(p - pos_ref) + K2*(p_dot - vel_ref) + K3*(theta - theta_ref)
 *                    + K4*theta_dot + K5*int_p ]
 *             (Note: Setting K5 = 0.0f or dt = 0.0f reduces this to the standard 4-state LQR).
 *
 *          2. Lateral / Yaw Steering Subsystem (2 states, Eq. 23-26 -> u2 = V_yaw = (V_L - V_R)/2):
 *             - delta:     Heading / yaw angle: (x_L - x_R) / wheelbase_m (radians)
 *             - delta_dot: Heading / yaw angular rate: (v_L - v_R) / wheelbase_m (rad/s)
 *
 *             Yaw Lock Control Law:
 *             V_yaw = - [ K6*(delta - yaw_ref) + K7*(delta_dot - yaw_rate_ref) ]
 *
 *          Left & Right Motor Armature Voltages:
 *             V_left  = Va + V_yaw + steering_cmd_voltage
 *             V_right = Va - V_yaw - steering_cmd_voltage
 */

#ifndef STM32F4XX_LQR_H_
#define STM32F4XX_LQR_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Default anti-windup clamping limit for integrated position state int_p (m*s).
 */
#define LQR_INT_X_MAX               1.5f           /*!< Max |int_pos| (m*s) for slope/offset compensation */

/**
 * @brief Maximum allowed position tracking error |p - pos_ref| (meters) for stall/tipping safety.
 */
#define LQR_ERR_X_MAX               1.0f           /*!< Max |err_pos| (m) so pitch balance always dominates */

/**
 * @brief Reference trajectory generator parameters (Ramp + First-Order Filter S-curve).
 */
#define LQR_ACCEL_MAX               0.25f           /*!< Maximum linear acceleration ramp rate (m/s^2) */
#define LQR_VEL_FILTER_TAU          0.35f           /*!< First-order velocity smoothing time constant tau_v (s) */

/**
 * @brief Default saturation limit for differential yaw lock voltage |V_yaw| (Volts).
 */
#define LQR_MAX_YAW_VOLTAGE         4.0f

#define LQR_MAX_VOLTAGE             12.0f

/**
 * @brief Unified LQR (4/5/7-State MIMO LQI + Yaw Lock) Controller Structure
 */
typedef struct {
    /* 7 State-feedback gains K = [K1, K2, K3, K4, K5, K6, K7] */
    float K1;               /*!< Position gain (V/m) */
    float K2;               /*!< Linear velocity gain (V/(m/s)) */
    float K3;               /*!< Pitch angle gain (V/rad) */
    float K4;               /*!< Pitch angular velocity gain (V/(rad/s)) */
    float K5;               /*!< Integrated position (memory) gain (V/(m*s)) */
    float K6;               /*!< Yaw / heading angle delta gain (V/rad) */
    float K7;               /*!< Yaw / heading angular rate delta_dot gain (V/(rad/s)) */

    /* Unified continuous reference states */
    float pos_ref;          /*!< Desired linear position p_ref (meters), integrated via trapezoidal rule */
    float vel_target;       /*!< Target linear velocity command (m/s) before trajectory shaping */
    float vel_ramp;         /*!< Acceleration-clamped intermediate velocity (m/s) */
    float vel_ref;          /*!< S-curve smoothed instantaneous reference velocity (m/s) used by LQR */
    float theta_ref;        /*!< Desired tilt angle trim theta_ref (radians) */
    float yaw_ref;          /*!< Desired heading / yaw angle delta_ref (radians) */
    float yaw_rate_ref;     /*!< Desired heading / yaw angular rate delta_dot_ref (rad/s) */

    /* 5th state: Integral of position error (Memory state) */
    float int_pos;          /*!< Accumulated position error integral: sum((p - pos_ref) * dt) (m*s) */
    float int_pos_limit;    /*!< Anti-windup saturation limit for |int_pos| (m*s) */

    /* Physical & hardware limits */
    float max_voltage;      /*!< Maximum motor voltage Va (default: 12.0f V) */
    float max_yaw_voltage;  /*!< Maximum differential yaw lock voltage V_yaw (default: 4.0f V) */
} LQR_t;

/**
 * @brief Type alias for backward compatibility with LQR_V2_t code
 */
typedef LQR_t LQR_V2_t;

/**
 * @brief  Initialize LQR controller with nominal 7-state gains and parameters.
 * @param  lqr: Pointer to LQR_t instance.
 */
void LQR_Init(LQR_t* lqr);

/**
 * @brief  Update all 7 LQR feedback gains K1..K7.
 * @param  lqr: Pointer to LQR_t instance.
 * @param  k1:  Position gain (V/m).
 * @param  k2:  Velocity gain (V/(m/s)).
 * @param  k3:  Pitch angle gain (V/rad).
 * @param  k4:  Pitch angular velocity gain (V/(rad/s)).
 * @param  k5:  Position integral gain (V/(m*s)).
 * @param  k6:  Yaw angle delta gain (V/rad).
 * @param  k7:  Yaw angular rate delta_dot gain (V/(rad/s)).
 */
void LQR_Set_Gains(LQR_t* lqr, float k1, float k2, float k3, float k4, float k5, float k6, float k7);

/**
 * @brief  Update longitudinal reference states for position, velocity, and tilt angle trim.
 * @param  lqr:       Pointer to LQR_t instance.
 * @param  pos_ref:   Desired position in meters.
 * @param  vel_ref:   Desired velocity in m/s.
 * @param  theta_ref: Desired tilt angle in radians.
 */
void LQR_Set_References(LQR_t* lqr, float pos_ref, float vel_ref, float theta_ref);

/**
 * @brief  Update yaw / heading reference states.
 * @param  lqr:          Pointer to LQR_t instance.
 * @param  yaw_ref:      Desired yaw angle delta_ref in radians.
 * @param  yaw_rate_ref: Desired yaw angular rate delta_dot_ref in rad/s.
 */
void LQR_Set_Yaw_References(LQR_t* lqr, float yaw_ref, float yaw_rate_ref);

/**
 * @brief  Reset the accumulated position integral state (int_p = 0).
 * @param  lqr: Pointer to LQR_t instance.
 */
void LQR_Reset_Integral(LQR_t* lqr);

/**
 * @brief  Update target linear velocity (ramped smoothly inside LQR_Compute using LQR_ACCEL_MAX).
 * @param  lqr:        Pointer to LQR_t instance.
 * @param  vel_target: Desired target linear velocity in m/s.
 */
void LQR_Set_Target_Velocity(LQR_t* lqr, float vel_target);

/**
 * @brief  Update the maximum motor output voltage
 * @param  lqr:        	Pointer to LQR_t instance.
 * @param  max_voltage:	Armature voltage limit in volts	
 */
void LQR_Set_Max_Voltage(LQR_t* lqr, float max_voltage);

/**
 * @brief  Reset all internal dynamic & reference states of the LQR controller
 *         (pos_ref, vel_ref, theta_ref, yaw_ref, yaw_rate_ref, and integrated position int_p).
 * @param  lqr: Pointer to LQR_t instance.
 */
void LQR_Reset_State(LQR_t* lqr);

/**
 * @brief  Compute the unified longitudinal 5-state LQI control output voltage Va = (V_L + V_R)/2
 *         with continuous Ramp + First-Order Filter (S-curve) reference shaping and Clamping Anti-Windup.
 * @param  lqr:   Pointer to LQR_t instance.
 * @param  p:     Current measured chassis position in meters.
 * @param  v:     Current measured chassis velocity in m/s.
 * @param  theta: Current measured tilt angle in radians.
 * @param  omega: Current measured tilt angular velocity in rad/s.
 * @param  dt:    Control loop sampling period in seconds (e.g. 0.005f; pass 0.0f for 4-state mode).
 * @return Computed longitudinal motor voltage Va clamped to [-max_voltage, +max_voltage].
 */
float LQR_Compute(LQR_t* lqr, float p, float v, float theta, float omega, float dt);

/**
 * @brief  Compute the lateral 2-state LQR yaw control voltage V_yaw = (V_L - V_R)/2.
 * @param  lqr:       Pointer to LQR_t instance.
 * @param  delta:     Current yaw angle delta = (x_L - x_R) / d in radians.
 * @param  delta_dot: Current yaw angular velocity delta_dot = (v_L - v_R) / d in rad/s.
 * @return Computed differential yaw voltage V_yaw clamped to [-max_yaw_voltage, +max_yaw_voltage].
 */
float LQR_Compute_Yaw(LQR_t* lqr, float delta, float delta_dot);

#ifdef __cplusplus
}
#endif

#endif /* STM32F4XX_LQR_H_ */
