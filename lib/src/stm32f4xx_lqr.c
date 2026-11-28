/**
 * @file    stm32f4xx_lqr.c
 * @author  Nguyen Hai Nam
 * @brief   Unified 7-State MIMO Linear Quadratic Integral & Yaw Steering (LQR) Controller Implementation.
 */

#include "stm32f4xx_lqr.h"

void LQR_Init(LQR_t* lqr)
{
    if (lqr == (void*)0)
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
    lqr->K1 = -30.5711f;        // -29.2797
    lqr->K2 = -33.4328f;        // -33.4328
    lqr->K3 = -48.8178f;        // -48.8178
    lqr->K4 = -0.5627f;         // -0.5627
    lqr->K5 = -7.7989f;         // -4.9989
    lqr->K6 =  2.0622f;         // 0.5622
    lqr->K7 =  0.1023f;         // 0.1023

    lqr->pos_ref      = 0.0f;
    lqr->vel_ref      = 0.0f;
    lqr->theta_ref    = 0.0f;
    lqr->yaw_ref      = 0.0f;
    lqr->yaw_rate_ref = 0.0f;

    lqr->int_p        = 0.0f;
    lqr->int_p_limit  = LQR_DEFAULT_INT_P_LIMIT;

    lqr->wheelbase_m     = LQR_DEFAULT_WHEELBASE_M;
    lqr->max_voltage     = 12.0f;
    lqr->max_yaw_voltage = LQR_DEFAULT_MAX_YAW_VOLTAGE;
    lqr->deadband_pwm    = 50.0f;
}

void LQR_Set_Gains(LQR_t* lqr, float k1, float k2, float k3, float k4, float k5, float k6, float k7)
{
    if (lqr == (void*)0)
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
    if (lqr == (void*)0)
    {
        return;
    }
    lqr->pos_ref   = pos_ref;
    lqr->vel_ref   = vel_ref;
    lqr->theta_ref = theta_ref;
}

void LQR_Set_Yaw_References(LQR_t* lqr, float yaw_ref, float yaw_rate_ref)
{
    if (lqr == (void*)0)
    {
        return;
    }
    lqr->yaw_ref      = yaw_ref;
    lqr->yaw_rate_ref = yaw_rate_ref;
}

void LQR_Reset_Integral(LQR_t* lqr)
{
    if (lqr == (void*)0)
    {
        return;
    }
    lqr->int_p = 0.0f;
}

void LQR_Reset_State(LQR_t* lqr)
{
    if (lqr == (void*)0)
    {
        return;
    }
    lqr->pos_ref      = 0.0f;
    lqr->vel_ref      = 0.0f;
    lqr->theta_ref    = 0.0f;
    lqr->yaw_ref      = 0.0f;
    lqr->yaw_rate_ref = 0.0f;
    lqr->int_p        = 0.0f;
}

float LQR_Compute(LQR_t* lqr, float p, float v, float theta, float omega, float dt)
{
    if (lqr == (void*)0)
    {
        return 0.0f;
    }

    /* Compute longitudinal state error terms */
    float err_p     = p - lqr->pos_ref;
    float err_v     = v - lqr->vel_ref;
    float err_theta = theta - lqr->theta_ref;
    float err_omega = omega; /* Desired pitch angular velocity is 0 */

    /* Update 5th state (Discrete-time Euler integration of position error):
     * x5[k] = x5[k-1] + (p[k] - pos_ref[k]) * dt
     */
    if (dt > 0.0f)
    {
        lqr->int_p += err_p * dt;

        /* Anti-windup clamping on integrated position error */
        if (lqr->int_p_limit > 0.0f)
        {
            if (lqr->int_p > lqr->int_p_limit)
            {
                lqr->int_p = lqr->int_p_limit;
            }
            else if (lqr->int_p < -lqr->int_p_limit)
            {
                lqr->int_p = -lqr->int_p_limit;
            }
        }
    }

    /* Longitudinal Control Law (States 1..5):
     * Va = - [ K1*err_p + K2*err_v + K3*err_theta + K4*err_omega + K5*int_p ]
     */
    float u = -(lqr->K1 * err_p +
                lqr->K2 * err_v +
                lqr->K3 * err_theta +
                lqr->K4 * err_omega +
                lqr->K5 * lqr->int_p);

    /* Output voltage saturation */
    if (u > lqr->max_voltage)
    {
        u = lqr->max_voltage;
    }
    else if (u < -lqr->max_voltage)
    {
        u = -lqr->max_voltage;
    }

    return u;
}

float LQR_Compute_Yaw(LQR_t* lqr, float delta, float delta_dot)
{
    if (lqr == (void*)0)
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
