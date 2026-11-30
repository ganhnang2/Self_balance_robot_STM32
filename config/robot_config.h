/**
 * @file    robot_config.h
 * @author  Nguyen Hai Nam
 * @brief   Global configuration parameters and symbolic constants for Self-Balancing Robot.
 * @details Contains physical parameters, control loop timing, actuator limits,
 *          motion targets, and safety failsafe thresholds.
 */

#ifndef ROBOT_CONFIG_H_
#define ROBOT_CONFIG_H_

#include <stdint.h>

/* =========================================================================
 * Mathematical & Unit Conversion Constants
 * ========================================================================= */
#define DEG_TO_RAD                  (3.14159265f / 180.0f)          /*!< Conversion factor: degrees to radians */
#define RAD_TO_DEG                  (180.0f / 3.14159265f)          /*!< Conversion factor: radians to degrees */

/* =========================================================================
 * Control Loop & Timing Configurations
 * ========================================================================= */
#define CONTROL_LOOP_FREQ_HZ        200.0f                          /*!< Balance control loop frequency (Hz) */
#define CONTROL_LOOP_DT             (1.0f / CONTROL_LOOP_FREQ_HZ)   /*!< Sampling period dt: 0.005 s (5 ms) */
#define TELEMETRY_DECIMATION        8U                              /*!< Telemetry decimation: 200 Hz / 8 = 25 Hz (40 ms) */

/* =========================================================================
 * Safety & Failsafe Thresholds
 * ========================================================================= */
#define ROBOT_FALLEN_ANGLE_DEG      35.0f                           /*!< Cutoff threshold: shuts down motors if |pitch| > 35° */
#define ROBOT_RECOVERY_ANGLE_DEG    10.0f                           /*!< Upright recovery window: [-10°, 10°] */
#define ROBOT_STABLE_TIME_S         2.0f                            /*!< Required stable upright duration before re-engaging (s) */
#define ROBOT_STABLE_TICKS          ((uint16_t)(ROBOT_STABLE_TIME_S * CONTROL_LOOP_FREQ_HZ)) /*!< 2.0s * 200Hz = 400 ticks */

/* =========================================================================
 * Equilibrium & Mechanical Trim Parameters
 * ========================================================================= */                          
#define ROBOT_OFFSET_DEG			0.00f							/*!< Default mechanical center-of-mass trim angle (degrees) */
#define ROBOT_WHEELBASE_M			0.185f							/*!< Distance between two wheels (meters) */

/* =========================================================================
 * Actuator & Motor Driver Parameters (TB6612 + Coreless/DC Motor)
 * ========================================================================= */
#define BATTERY_VOLTAGE             12.0f                           /*!< Nominal battery pack voltage (V) */
#define MOTOR_PWM_MAX_ARR           2000                            /*!< TIM3 ARR period register (12.5 kHz PWM frequency) */
#define MOTOR_L_DEADBAND_PWM        50.000f                        /*!< PWM deadband count to overcome mechanical friction (75% * 0.85V) */
#define MOTOR_R_DEADBAND_PWM        50.000f                        /*!< PWM deadband count to overcome mechanical friction (75% * 0.6V) */

/* =========================================================================
 * Joystick Remote Control Limits & Reference Smoothing (Proportional Mapping)
 * ========================================================================= */
#define DRIVE_VELOCITY_MAX              0.2f                        /*!< Max forward/reverse velocity at 100% joystick (m/s) */
#define STEERING_VOLTAGE_MAX            1.8f                        /*!< Max differential steering voltage at 100% joystick (V) */
#define VEL_REF_LOCK_THRESHOLD          0.005f                      /*!< Velocity ref threshold below which position lock engages (m/s) */
#define MOTION_WATCHDOG_TIMEOUT_S       20UL                        /*!< Auto-stop watchdog timeout if no new motion command arrives (s) */

#endif /* ROBOT_CONFIG_H_ */

