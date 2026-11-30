/**
 * @file    stm32f4xx_lqr.c
 * @author  Nguyen Hai Nam
 * @brief   Unified 7-State MIMO Linear Quadratic Integral & Yaw Steering (LQR) Controller Implementation.
 */

#include "stm32f4xx_lqr.h"
#include <stddef.h>
#include <math.h>

void LQR_Init(LQR_t* lqr)
{
    if (lqr == NULL)
    {
        return;
    }

    /* Historical tuning notes & nominal 7-state MIMO LQR gains (from lqr_controller.m & experiments):
     * - K_set1 = [-7.0711  -27.9670  -40.3837  -3.5627]: Initial 4-state gain (oscillates & drifts)
     * - K_set5 = [-30.0711 -33.2567  -41.3840  -0.5627]: Optimal 4-state gain (deadband=80, alpha=0.05)
     * - K_set7 (7-state MIMO LQI + Yaw Lock, Ts = 0.005s, d = 0.185m):
     *     Longitudinal (States 1..5): K1 = -30.5711, K2 = -33.4328, K3 = -48.8178, K4 = -0.5627, K5 = -4.9989
     *     Lateral Yaw  (States 6..7): K6 =   0.5622, K7 =   0.1023
     */
    lqr->K1 = -30.5711f;        // -30.5711
    lqr->K2 = -33.4328f;        // -33.4328
    lqr->K3 = -48.8178f;        // -48.8178
    lqr->K4 = -0.5627f;         // -0.5627
    lqr->K5 = -5.063f;        // -7.7989
    lqr->K6 =  8.063f;        	// 2.063  
    lqr->K7 =  0.1023f;         // 0.1023

    lqr->pos_ref      = 0.0f;
    lqr->vel_target   = 0.0f;
    lqr->vel_ramp     = 0.0f;
    lqr->vel_ref      = 0.0f;
    lqr->theta_ref    = 0.0f;
    lqr->yaw_ref      = 0.0f;
    lqr->yaw_rate_ref = 0.0f;

    lqr->int_pos       = 0.0f;
    lqr->int_pos_limit = LQR_INT_X_MAX;

    lqr->max_voltage     = LQR_MAX_VOLTAGE;
    lqr->max_yaw_voltage = LQR_MAX_YAW_VOLTAGE;
}

void LQR_Set_Gains(LQR_t* lqr, float k1, float k2, float k3, float k4, float k5, float k6, float k7)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->K1 = k1;
    lqr->K2 = k2;
    lqr->K3 = k3;
    lqr->K4 = k4;
    lqr->K5 = k5;
    lqr->K6 = k6;
    lqr->K7 = k7;
}

void LQR_Set_References(LQR_t* lqr, float pos_ref, float vel_ref, float theta_ref)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->pos_ref    = pos_ref;
    lqr->vel_target = vel_ref;
    lqr->vel_ramp   = vel_ref;
    lqr->vel_ref    = vel_ref;
    lqr->theta_ref  = theta_ref;
}

void LQR_Set_Target_Velocity(LQR_t* lqr, float vel_target)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->vel_target = vel_target;
}

void LQR_Set_Yaw_References(LQR_t* lqr, float yaw_ref, float yaw_rate_ref)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->yaw_ref      = yaw_ref;
    lqr->yaw_rate_ref = yaw_rate_ref;
}

void LQR_Set_Max_Voltage(LQR_t* lqr, float max_voltage)
{
	if (lqr == NULL)
    {
        return;
    }
    lqr->max_voltage = max_voltage;
}

void LQR_Reset_Integral(LQR_t* lqr)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->int_pos = 0.0f;
}

void LQR_Reset_State(LQR_t* lqr)
{
    if (lqr == NULL)
    {
        return;
    }
    lqr->pos_ref      = 0.0f;
    lqr->vel_target   = 0.0f;
    lqr->vel_ramp     = 0.0f;
    lqr->vel_ref      = 0.0f;
    lqr->theta_ref    = 0.0f;
    lqr->yaw_ref      = 0.0f;
    lqr->yaw_rate_ref = 0.0f;
    lqr->int_pos      = 0.0f;
}

float LQR_Compute(LQR_t* lqr, float p, float v, float theta, float omega, float dt)
{
    if (lqr == NULL)
    {
        return 0.0f;
    }

    /* Unified Continuous Reference Trajectory Generator (Ramp + 1st-Order Filter S-curve):
     *   1. Linear acceleration ramp: vel_target -> vel_ramp (clamped by LQR_ACCEL_MAX).
     *   2. First-order smoothing:    vel_ramp   -> vel_ref  (time constant LQR_VEL_FILTER_TAU).
     *   3. Trapezoidal integration:  pos_ref   += 0.5 * (vel_prev + vel_ref) * dt.
     *   Note: pos_ref is preserved (never overwritten by p) so the robot always returns to
     *         its original reference position after an external push. */
    if (dt > 0.0f)
    {
        float dv_max = LQR_ACCEL_MAX * dt;
        if (lqr->vel_target > lqr->vel_ramp + dv_max)
        {
            lqr->vel_ramp += dv_max;
        }
        else if (lqr->vel_target < lqr->vel_ramp - dv_max)
        {
            lqr->vel_ramp -= dv_max;
        }
        else
        {
            lqr->vel_ramp = lqr->vel_target;
        }

        float vel_prev = lqr->vel_ref;
        float alpha    = dt / (LQR_VEL_FILTER_TAU + dt);
        lqr->vel_ref  += alpha * (lqr->vel_ramp - lqr->vel_ref);

        lqr->pos_ref  += 0.5f * (vel_prev + lqr->vel_ref) * dt;
    }
    else
    {
        lqr->vel_ramp = lqr->vel_target;
        lqr->vel_ref  = lqr->vel_target;
    }

    /* Compute longitudinal state error terms & clamp err_pos to [-LQR_ERR_X_MAX, +LQR_ERR_X_MAX]
     * so pitch balance (K3*theta) always dominates even when pushed far away from pos_ref. */
    float err_pos = p - lqr->pos_ref;
    if (err_pos > LQR_ERR_X_MAX)
    {
        err_pos = LQR_ERR_X_MAX;
    }
    else if (err_pos < -LQR_ERR_X_MAX)
    {
        err_pos = -LQR_ERR_X_MAX;
    }

    float err_vel   = v - lqr->vel_ref;
    float err_theta = theta - lqr->theta_ref;
    float err_omega = omega;    /* Desired pitch angular velocity is 0 */

    /* Evaluate unsaturated control voltage before integral update for Clamping Anti-Windup */
    float V_a_unsat = -(lqr->K1 * err_pos
                      + lqr->K2 * err_vel
                      + lqr->K3 * err_theta
                      + lqr->K4 * err_omega
                      + lqr->K5 * lqr->int_pos);

    /* Update 5th state (Integrated position error) with Clamping Anti-Windup:
     * Integrate only when motor voltage is unsaturated; clamped by +/-int_pos_limit. */
    if (dt > 0.0f)
    {
        if (fabsf(V_a_unsat) < lqr->max_voltage)
        {
            lqr->int_pos += err_pos * dt;

            if (lqr->int_pos_limit > 0.0f)
            {
                if (lqr->int_pos > lqr->int_pos_limit)
                {
                    lqr->int_pos = lqr->int_pos_limit;
                }
                else if (lqr->int_pos < -lqr->int_pos_limit)
                {
                    lqr->int_pos = -lqr->int_pos_limit;
                }
            }

            V_a_unsat = -(lqr->K1 * err_pos
                        + lqr->K2 * err_vel
                        + lqr->K3 * err_theta
                        + lqr->K4 * err_omega
                        + lqr->K5 * lqr->int_pos);
        }
    }

    /* Output voltage saturation */
    float V_a = V_a_unsat;
    if (V_a > lqr->max_voltage)
    {
        V_a = lqr->max_voltage;
    }
    else if (V_a < -lqr->max_voltage)
    {
        V_a = -lqr->max_voltage;
    }

    return V_a;
}

float LQR_Compute_Yaw(LQR_t* lqr, float delta, float delta_dot)
{
    if (lqr == NULL)
    {
        return 0.0f;
    }

    /* Compute yaw angle and yaw angular velocity errors (States 6 & 7) */
    float err_delta     = delta - lqr->yaw_ref;
    float err_delta_dot = delta_dot - lqr->yaw_rate_ref;

    /* Lateral Yaw Control Law (States 6..7):
     * V_yaw = - [ K6*(delta - yaw_ref) + K7*(delta_dot - yaw_rate_ref) ]
     */
    float v_yaw = -(lqr->K6 * err_delta +
                    lqr->K7 * err_delta_dot);

    /* Differential yaw voltage saturation */
    if (v_yaw > lqr->max_yaw_voltage)
    {
        v_yaw = lqr->max_yaw_voltage;
    }
    else if (v_yaw < -lqr->max_yaw_voltage)
    {
        v_yaw = -lqr->max_yaw_voltage;
    }

    return v_yaw;
}
