/**
 * @file    main.c
 * @author  Nam Nguyen Hai
 * @brief   Main application for STM32F401CCU6 Two-Wheeled Self-Balancing Robot.
 *
 * @details Implements a 7-state MIMO Linear Quadratic Integral & Yaw Lock (LQR v2)
 *          controller running in a hard real-time 200 Hz (5 ms) timer interrupt (TIM2).
 *          Sensor fusion (MPU-6050 + Kalman Filter) and wheel odometry (Quadrature Encoders)
 *          feed the 7 states [position, velocity, pitch angle, pitch rate, integrated position,
 *          yaw angle delta, yaw rate delta_dot] into the decoupled control laws:
 *
 *              Va    = - [ K1*(p - p_ref) + K2*(v - v_ref) + K3*(theta - theta_ref) + K4*omega + K5*int_p ]
 *              V_yaw = - [ K6*(delta - yaw_ref) + K7*(delta_dot - yaw_rate_ref) ]
 *
 *          The background loop handles online parameter tuning via Bluetooth (HC-05),
 *          remote directional steering and real-time IMU telemetry.
 *
 * @note    Per user request, OLED display updates are omitted to keep the execution
 *          lean and focused on real-time motor control and telemetry streaming.
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

/* CMSIS & Architecture Headers */
#include "stm32f4xx.h"
#include "core_cm4.h"

/* Board Configuration & Peripheral Drivers */
#include "pin_config.h"
#include "nvic_config.h"
#include "robot_config.h"
#include "stm32f4xx_utils.h"

/* External Component Libraries */
#include "stm32f4xx_motor.h"
#include "stm32f4xx_mpu6050.h"
#include "stm32f4xx_kalman.h"
#include "stm32f4xx_lqr.h"
#include "stm32f4xx_hc05.h"

/* =========================================================================
 * Global Hardware & Library Handles
 * ========================================================================= */
static MPU6050_t     imu;
static Kalman_t      kalmanFilter;
static LQR_t         lqrController;
static HC05_Device_t hc05;
static volatile Robot_Mode_t robotMode = ROBOT_MODE_FALLEN;

/* =========================================================================
 * System State & Telemetry Variables
 * ========================================================================= */
static HC05_Telemetry_t  telemetry               = { 0 };            /*!< Telemetry packet updated in TIM2 ISR, sent in main() */
static volatile float    thetaOffset_deg         = ROBOT_OFFSET_DEG; /*!< Mechanical balance equilibrium trim angle (degrees) */
static volatile float    steering_voltage        = 0.0f;             /*!< Turning differential voltage (V) */
static volatile float    target_vel_ref          = 0.0f;             /*!< Target linear velocity command from joystick (m/s) */
static volatile float    target_steering_voltage = 0.0f;             /*!< Target turning voltage command from joystick (V) */
static volatile uint32_t last_motion_cmd_tick    = 0U;               /*!< DWT cycle tick of the latest received motion command */
static volatile bool     motion_cmd_active       = false;            /*!< True while a non-zero motion command is latched */
static volatile uint8_t  telemetry_flag          = 0U;               /*!< Flag to trigger Bluetooth telemetry in main */

/* =========================================================================
 * Private Function Prototypes
 * ========================================================================= */
static void ControlLoop_Timer_Init(void);
static int32_t Voltage_To_PWM(float voltage, float deadband);
static void Robot_State_Reset(void);
static inline float clampf(float val, float min_val, float max_val);
static float apply_ramp(float current, float target, float max_rate, float dt);
static void Telemetry_Frame_Packing(float pitch, float pitch_rate,
                                    float pos_m, float vel_m_s,
                                    float v_bal, float delta_rad,
                                    float delta_dot_r, float v_yaw_lock);
static float Robot_Clampf(float val, float min, float max);
static float Robot_Apply_Ramp(float current_val, float target_val, float rate, float dt);

/* =========================================================================
 * Main Entry Point
 * ========================================================================= */
int main(void)
{
    /* 1. Core & FPU Initialization (handled in SystemInit, verified here) */
    enable_FPU();

    /* 2. Configure Hardware GPIO Pins
     *    - PC13: On-board Blue LED
     *    - PA1, PA2, PA3: HC-05 Bluetooth
     *    - PB8, PB9: MPU-6050 I2C1
     *    - PA12, PB12-PB15, PB4-PB5: TB6612 Motor Driver (Direction + TIM3 PWM)
     *    - PA8-PA9, PB6-PB7: Wheel Encoders (TIM1 & TIM4)
     */
    Pin_Config_All();

    /* 3. Configure NVIC Priority Grouping and Interrupts */
    NVIC_Config_All();

    /* 4. Initialize Actuators & Motor Encoders */
    TB6612_Init();
    TB6612_Coast();
    Motor_Encoder_Init();

    /* 5. Initialize HC-05 Bluetooth Interface (USART2 @ 115200 baud) */
    HC05_Init(&hc05, NULL);

    /* 6. Initialize 7-State LQR (LQI + Yaw Lock) Controller Structure */
    LQR_Init(&lqrController);
    lqrController.max_voltage  = BATTERY_VOLTAGE;

    /* Pre-load initial 7 LQR gains into HC-05 structure so partial single-gain Bluetooth updates preserve other gains */
    hc05.lqr.K1 = lqrController.K1;
    hc05.lqr.K2 = lqrController.K2;
    hc05.lqr.K3 = lqrController.K3;
    hc05.lqr.K4 = lqrController.K4;
    hc05.lqr.K5 = lqrController.K5;
    hc05.lqr.K6 = lqrController.K6;
    hc05.lqr.K7 = lqrController.K7;

    /* 7. Initialize Kalman Filter for Pitch Estimation */
    Kalman_Init(&kalmanFilter);
	
	/* 8. Initialize MPU-6050 6-DoF IMU (Fast Mode 400 kHz on I2C1) */
	uint8_t count = 0;
	while (MPU6050_Init(&imu, NULL) != MPU6050_OK)
	{
		if (count >= 500)
			break;
		 count++;
		delay(1);
	}

    /* 9. Visual Notice: Calibration Phase Starting
     *    Keep the robot stationary and upright during this 1-second phase!
     */
    for (uint8_t i = 0; i < 6; i++)
    {
        LED_BUILTIN_TOGGLE();
        delay(50);
    }
    LED_BUILTIN_ON(); // LED active during calibration

    /* Calibrate zero-rate gyro drift offsets */
    MPU6050_CalibrateGyro(&imu, 400);

    /* Pre-seed Kalman filter with initial accelerometer tilt angle */
    MPU6050_ReadScaledData(&imu);
    float init_pitch = atan2f(-imu.ScaledData.Accel_X, imu.ScaledData.Accel_Z) * RAD_TO_DEG;
    Kalman_SetAngle(&kalmanFilter, init_pitch);
    telemetry.theta    = init_pitch;
    telemetry.setpoint = thetaOffset_deg;

    /* Check initial orientation before enabling control */
    float init_error = fabsf(init_pitch - thetaOffset_deg);
    if (init_error < ROBOT_RECOVERY_ANGLE_DEG)
    {
        robotMode = ROBOT_MODE_HOLDING;
        LED_BUILTIN_ON();  /* LED BuiltIn is ON when robot operates normally */
    }
    else
    {
        robotMode = ROBOT_MODE_FALLEN;
        LED_BUILTIN_OFF(); /* LED BuiltIn is OFF when the robot falls over */
    }

    Robot_State_Reset();

    /* 10. Start Hard Real-Time Control Loop Timer (TIM2 @ 200 Hz / 5 ms) */
    ControlLoop_Timer_Init();

    /* =====================================================================
     * Background Superloop
     * Handles non-time-critical asynchronous tasks:
     *   - Bluetooth packet reception & LQR gain updates
     *   - Telemetry frame transmission to PC
     *   - Direction steering commands
     * ===================================================================== */
    uint8_t rx_buffer[CMD_MAX_LEN];

    while (1)
    {
        /* -----------------------------------------------------------------
         * 1. Process Incoming Bluetooth Packets from HC-05
         * ----------------------------------------------------------------- */
        if (HC05_Receive_Frame(&hc05, rx_buffer))
        {
            /* Check if new 7-State LQR Feedback Gains (K1..K7) were received */
            if (HC05_Is_LQR_Parameter_New(&hc05))
            {
                float k1, k2, k3, k4, k5, k6, k7;
                HC05_Get_LQR_V2_Parameters(&hc05, &k1, &k2, &k3, &k4, &k5, &k6, &k7);
                LQR_Set_Gains(&lqrController, k1, k2, k3, k4, k5, k6, k7);
            }

            /* Check if new Static Equilibrium Balance Setpoint (theta_offset) was received */
            if (HC05_Is_Setpoint_New(&hc05))
            {
                thetaOffset_deg = HC05_Get_Setpoint(&hc05);
            }

            /* Check if new Motion / Direction Control Command was received */
            if (HC05_Is_Control_Command_New(&hc05))
            {
                int8_t vel_pct = 0;
                int8_t turn_pct = 0;
                HC05_Get_Control_Command(&hc05, &vel_pct, &turn_pct);

                /* Latch target references continuously until STOP or watchdog timeout.
                 * State transitions are handled atomically inside TIM2_IRQHandler FSM. */
                last_motion_cmd_tick    = System_Get_Tick();
                target_vel_ref          = (float)vel_pct * (DRIVE_VELOCITY_MAX / 100.0f);
                target_steering_voltage = (float)turn_pct * (STEERING_VOLTAGE_MAX / 100.0f);
                motion_cmd_active       = (vel_pct != 0 || turn_pct != 0);
				
				// When user sends STOP command and robot is moving, braking immediately
				if (!motion_cmd_active && robotMode == ROBOT_MODE_MOVING)
				{
					robotMode = ROBOT_MODE_BRAKING;
				}
				else
				{
					robotMode = ROBOT_MODE_MOVING;
				}
            }
        }

        /* -----------------------------------------------------------------
         * 2. Transmit Response Telemetry to PC (hc05_fast_plotter.py)
         * ----------------------------------------------------------------- */
        if (telemetry_flag)
        {
            telemetry_flag = 0;

            /* Take an atomic snapshot of the telemetry struct before DMA formatting */
            HC05_Telemetry_t tx_snap;
            __disable_irq();
            tx_snap = telemetry;
            __enable_irq();

            HC05_Send_Response_Frame(&hc05, &tx_snap);
        }
    }
}

/* =========================================================================
 * Control Loop Timer Setup (TIM2)
 * Configures TIM2 for periodic 200 Hz update interrupts (5 ms interval).
 * ========================================================================= */
static void ControlLoop_Timer_Init(void)
{
    /* Enable TIM2 clock on APB1 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* Prescaler: 1 tick = 1 microsecond (1 MHz) */
    TIM2->PSC = (SystemCoreClock / 1000000UL) - 1UL;

    /* Auto-Reload: 5000 ticks = 5000 us = 5 ms (200 Hz) */
    TIM2->ARR = (uint32_t)(CONTROL_LOOP_DT * 1000000.0f) - 1UL;

    /* Clear update interrupt flag */
    TIM2->SR &= ~TIM_SR_UIF;

    /* Enable Update Interrupt (UIE) */
    TIM2->DIER |= TIM_DIER_UIE;

    /* Enable counter */
    TIM2->CR1 |= TIM_CR1_CEN;
}

/* =========================================================================
 * Voltage to PWM Converter with Linear Stiction Deadband Compensation
 * ========================================================================= */
static int32_t Voltage_To_PWM(float voltage, float deadband)
{
    if (fabsf(voltage) < 0.05f)
    {
        return 0;
    }

    /* Linear deadband offset mapping: maps |voltage| in (0, Vbat] smoothly to (deadband, ARR].
     * Preserves proportional LQR gain slope in the small-signal region instead of flat-clamping. */
    float norm_v = fabsf(voltage) / BATTERY_VOLTAGE;
    float duty   = deadband + norm_v * ((float)MOTOR_PWM_MAX_ARR - deadband);

    /* Saturation clamping */
    if (duty > (float)MOTOR_PWM_MAX_ARR)
    {
        duty = (float)MOTOR_PWM_MAX_ARR;
    }

    int32_t pwm = (int32_t)duty;
    return (voltage > 0.0f) ? pwm : -pwm;
}

static void Robot_State_Reset(void)
{
    Motor_Encoder_Reset();
    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.setpoint      = thetaOffset_deg;
    steering_voltage        = 0.0f;
    target_vel_ref          = 0.0f;
    target_steering_voltage = 0.0f;
    motion_cmd_active       = false;
    last_motion_cmd_tick    = System_Get_Tick();
    LQR_Reset_State(&lqrController);
}

static inline float clampf(float val, float min_val, float max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

static float apply_ramp(float current, float target, float max_rate, float dt)
{
    float step = max_rate * dt;
    float diff = target - current;

    if (diff > step)  return current + step;
    if (diff < -step) return current - step;
    return target;
}

static void Telemetry_Frame_Packing(float pitch, float pitch_rate,
                                    float pos_m, float vel_m_s,
                                    float v_bal, float delta_rad,
                                    float delta_dot_r, float v_yaw_lock)
{
    telemetry.theta         = pitch;
    telemetry.theta_dot     = pitch_rate;
    telemetry.delta_dot_dps = delta_dot_r * RAD_TO_DEG;
    telemetry.setpoint      = thetaOffset_deg;
    telemetry.x             = pos_m;
    telemetry.x_dot         = vel_m_s;
    telemetry.Va            = v_bal;
    telemetry.int_pos       = lqrController.int_pos;
    telemetry.pos_ref       = lqrController.pos_ref;
    telemetry.vel_ref       = lqrController.vel_ref;
    telemetry.err_pos       = pos_m - lqrController.pos_ref;
    telemetry.delta_err_deg = (delta_rad - lqrController.yaw_ref) * RAD_TO_DEG;
    telemetry.V_yaw         = v_yaw_lock;
}

/* =========================================================================
 * HARD REAL-TIME INTERRUPT SERVICE ROUTINES
 * ========================================================================= */

/**
 * @brief  TIM2 Interrupt Handler - Executes LQR Balancing Control Loop at 100 Hz.
 *         Configured with highest NVIC priority (Level 0).
 */
void TIM2_IRQHandler(void)
{
    static uint8_t telemetry_div = 0;

    if (TIM2->SR & TIM_SR_UIF)
    {
        TIM2->SR &= ~TIM_SR_UIF;

        /* 1. Read MPU-6050 Scaled Sensor Data */
        float pitch      = 0.0f;
        float pitch_rate = 0.0f;
        if (MPU6050_ReadScaledData(&imu) == MPU6050_OK)
        {
            float ax = imu.ScaledData.Accel_X;
            float ay = imu.ScaledData.Accel_Y;
            float az = imu.ScaledData.Accel_Z;
            float gy = imu.ScaledData.Gyro_Y;

            /* Compute raw pitch from accelerometer: atan2(-ax, az) */
            float accel_pitch = atan2f(-ax, az) * RAD_TO_DEG;

            /* Fuse accelerometer and gyroscope with Kalman filter */
            pitch      = Kalman_GetAngle(&kalmanFilter, accel_pitch, gy, CONTROL_LOOP_DT);
            pitch_rate = Kalman_GetRate(&kalmanFilter);
        }
        else
        {
            return;
        }

        /* Local state variables for this control tick (used by actuation & telemetry packing) */
        float pos_m       = 0.0f;
        float vel_m_s     = 0.0f;
        float delta_rad   = 0.0f;
        float delta_dot_r = 0.0f;
        float v_bal       = 0.0f;
        float v_yaw_lock  = 0.0f;

        /* 2. Global Safety Failsafe Guard (Overrides any state if fallen) */
        float pitch_error_deg = pitch - thetaOffset_deg;
        static uint16_t s_stable_ticks = 0;

        if (fabsf(pitch_error_deg) > ROBOT_FALLEN_ANGLE_DEG)
        {
            if (robotMode != ROBOT_MODE_FALLEN)
            {
                robotMode = ROBOT_MODE_FALLEN;
                TB6612_Coast();
                LED_BUILTIN_OFF();  /* LED BuiltIn is OFF when the robot falls over */
            }
            s_stable_ticks = 0;
            Robot_State_Reset();
        }

        /* 3. Finite State Machine (FSM): FALLEN / HOLDING / MOVING / BRAKING */
        if (robotMode == ROBOT_MODE_FALLEN)
        {
            /* Recovery check: require robot to stay upright within [-10°, +10°] for 2.0s */
            if (fabsf(pitch_error_deg) <= ROBOT_RECOVERY_ANGLE_DEG)
            {
                s_stable_ticks++;
                if (s_stable_ticks >= ROBOT_STABLE_TICKS)
                {
                    s_stable_ticks = 0;
                    Robot_State_Reset();
                    robotMode = ROBOT_MODE_HOLDING;
                    LED_BUILTIN_ON();
                }
                else
                {
                    Robot_State_Reset();
                    TB6612_Short_Brake();
                }
            }
            else
            {
                s_stable_ticks = 0;
                Robot_State_Reset();
                TB6612_Coast();
            }
        }
        else
        {
            /* Update Wheel Encoders and Read Chassis Linear & Lateral Yaw States */
            Motor_Encoder_Update();
            pos_m   = Motor_Get_Chassis_Position() * 0.001f;                              // mm -> m
            vel_m_s = Motor_Get_Chassis_Linear_Velocity(CONTROL_LOOP_DT) * 0.001f;        // mm/s -> m/s

            /* Compute 6th and 7th states: Yaw angle delta (rad) and Yaw rate delta_dot (rad/s) */
            float pos_L_m   = Motor_Get_Position(MOTOR_LEFT_SIDE)  * 0.001f;
            float pos_R_m   = Motor_Get_Position(MOTOR_RIGHT_SIDE) * 0.001f;
            float vel_L_m_s = Motor_Get_Velocity(MOTOR_LEFT_SIDE,  CONTROL_LOOP_DT) * 0.001f;
            float vel_R_m_s = Motor_Get_Velocity(MOTOR_RIGHT_SIDE, CONTROL_LOOP_DT) * 0.001f;
            float inv_d     = 1.0f / ROBOT_WHEELBASE_M;
            delta_rad       = (pos_L_m - pos_R_m) * inv_d;
            delta_dot_r     = (vel_L_m_s - vel_R_m_s) * inv_d;

            /* Motion Command Watchdog: auto-stop if no new command arrives within timeout */
            if (motion_cmd_active)
            {
                uint32_t elapsed_seconds = (uint32_t)((System_Get_Tick() - last_motion_cmd_tick) / SystemCoreClock);
                if (elapsed_seconds >= MOTION_WATCHDOG_TIMEOUT_S)
                {
                    target_vel_ref          = 0.0f;
                    target_steering_voltage = 0.0f;
                    motion_cmd_active       = false;
                }
            }

            /* Active FSM state transitions & linear ramp trajectory update */
            switch (robotMode)
            {
                case ROBOT_MODE_HOLDING:
                    if (motion_cmd_active)
                    {
                        robotMode             = ROBOT_MODE_MOVING;
                        lqrController.vel_ref = apply_ramp(lqrController.vel_ref, target_vel_ref, ACCEL_MAX, CONTROL_LOOP_DT);
                        lqrController.pos_ref = pos_m;
                        steering_voltage      = target_steering_voltage;
                    }
                    else
                    {
                        lqrController.vel_ref = 0.0f;
                        steering_voltage      = 0.0f;
                        /* Preserve lqrController.pos_ref so external pushes are pulled back */
                    }
                    break;

                case ROBOT_MODE_MOVING:
                    if (!motion_cmd_active)
                    {
                        robotMode             = ROBOT_MODE_BRAKING;
                        lqrController.vel_ref = apply_ramp(lqrController.vel_ref, 0.0f, ACCEL_MAX, CONTROL_LOOP_DT);
                        lqrController.pos_ref = pos_m;
                        steering_voltage      = 0.0f;
                    }
                    else
                    {
                        lqrController.vel_ref = apply_ramp(lqrController.vel_ref, target_vel_ref, ACCEL_MAX, CONTROL_LOOP_DT);
                        lqrController.pos_ref = pos_m;
                        steering_voltage      = target_steering_voltage;
                    }
                    break;

                case ROBOT_MODE_BRAKING:
                    if (motion_cmd_active)
                    {
                        robotMode             = ROBOT_MODE_MOVING;
                        lqrController.vel_ref = apply_ramp(lqrController.vel_ref, target_vel_ref, ACCEL_MAX, CONTROL_LOOP_DT);
                        lqrController.pos_ref = pos_m;
                        steering_voltage      = target_steering_voltage;
                    }
                    else
                    {
                        lqrController.vel_ref = apply_ramp(lqrController.vel_ref, 0.0f, ACCEL_MAX, CONTROL_LOOP_DT);
                        lqrController.pos_ref = pos_m;  /* Release position lock for smooth braking */
                        steering_voltage      = 0.0f;

                        /* Transition to position hold once velocity & reference settle */
                        if (fabsf(lqrController.vel_ref) <= VEL_REF_LOCK_THRESHOLD &&
                            fabsf(vel_m_s) <= 0.03f)
                        {
                            lqrController.vel_ref = 0.0f;
                            lqrController.pos_ref = pos_m;
                            robotMode             = ROBOT_MODE_HOLDING;
                        }
                    }
                    break;

                default:
                    robotMode             = ROBOT_MODE_HOLDING;
                    lqrController.vel_ref = 0.0f;
                    steering_voltage      = 0.0f;
                    break;
            }

            /* Convert angle and angular velocity to standard SI units */
            float theta_rad = pitch_error_deg * DEG_TO_RAD;
            float omega_rad = pitch_rate * DEG_TO_RAD;

            /* Compute longitudinal balance voltage Va (Volts) using States 1..5 */
            v_bal = LQR_Compute(&lqrController, pos_m, vel_m_s, theta_rad, omega_rad, CONTROL_LOOP_DT);

            /* Lateral yaw-lock control: unlock while actively steering, lock otherwise */
            if (robotMode == ROBOT_MODE_MOVING && fabsf(steering_voltage) > 0.05f)
            {
                lqrController.yaw_ref = delta_rad;
                v_yaw_lock            = 0.0f;
            }
            else
            {
                v_yaw_lock = LQR_Compute_Yaw(&lqrController, delta_rad, delta_dot_r);
            }

            /* Differential steering & yaw-lock mixer */
            float v_left  = v_bal + steering_voltage + v_yaw_lock;
            float v_right = v_bal - steering_voltage - v_yaw_lock;

            /* Convert output voltage to PWM compare values */
            int32_t pwm_left  = Voltage_To_PWM(v_left,  MOTOR_L_DEADBAND_PWM);
            int32_t pwm_right = Voltage_To_PWM(v_right, MOTOR_R_DEADBAND_PWM);

            /* Drive motors via TB6612 H-bridge */
            TB6612_Control_Motors(pwm_left, pwm_right);
        }

        /* 5. Decimate Telemetry Flag for Background Loop */
        telemetry_div++;
        if (telemetry_div >= TELEMETRY_DECIMATION)
        {
            Telemetry_Frame_Packing(pitch, pitch_rate, pos_m, vel_m_s,
                                    v_bal, delta_rad, delta_dot_r, v_yaw_lock);
            telemetry_div = 0;
            telemetry_flag = 1;
        }
    }
}

/**
 * @brief  USART2 Interrupt Handler for HC-05 Bluetooth reception (IDLE line detection).
 */
void USART2_IRQHandler(void)
{
    HC05_IRQ_Handler(&hc05);
}

/**
 * @brief  DMA1 Stream 6 Interrupt Handler for HC-05 Bluetooth TX DMA.
 */
void DMA1_Stream6_IRQHandler(void)
{
    HC05_TX_DMA_IRQHandler(&hc05);
}

/**
 * @brief 	DMA1 Stream 5 Interrupt Handler for HC-05 Bluetooth RX DMA.
 * @note   	Disabled if RX reception is handled entirely by USART2 IDLE interrupt
 */
/*
void DMA1_Stream5_IRQHandler(void)
{
    HC05_RX_DMA_IRQHandler(&hc05);
}
*/

/**
 * @brief 	DMA1 Stream 7 Interrupt Handler for OLED SSD1306
 */
/*
void DMA1_Stream7_IRQHandler(void)
{
    OLED_DMA_IRQ_Handler();
}
*/