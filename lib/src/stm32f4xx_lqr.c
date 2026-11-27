/**
 * @file    stm32f4xx_lqr.c
 * @author  Nguyen Hai Nam
 * @brief   Linear Quadratic Regulator (LQR) Controller Implementation.
 */

#include "stm32f4xx_lqr.h"

void LQR_Init(LQR_t* lqr)
{
    if (lqr == (void*)0)
    {
        return;
    }

    /* Nominal gains calculated from Matlab scripts (lqr_controller.m) */
	// K1 = [-7.0711  -27.9670  -40.3837   -3.5627] 		
	// -> Initital gain: The robot is able to maintain balance, but it exhibits heavily oscillations and drifting
	
	// K2 = [-7.0711  -40.2567  -40.384    -2.756]  		
	// -> With the updated K matrix values, the robot remains stable balance and avoids major drift 
	// (staying within ~3.6 cm), though it still exhibits noticeable oscillation
	
	// K3 = K2 / 2.4 = [-2.9463  -33.4328 -41.8178 -0.654375] 
	// -> The robot behaves similarly to when using the K2 matrix values. In addition, an added  
	// drawback is that it cannot return to its original position after being pushed
	
	// K4 = [-7.0711  -40.2567  -40.384    -0.5627], deadband_pwm = 0, setpoint = 0.54
	// Advantage: The robot maintains stable balance and can return to its original position when subjected to an external force.
	// Drawback: It still oscillates within ±1° around the setpoint of 1.00°.
	
	// K5 = [-30.0711  -33.2567  -41.384    -0.5627], deadband_pwm = 80, setpoint = 0.54, EMA Motor Alpha = 0.05
	// Evaluation: 
	// The robot balances perfectly and quickly responds to move back to its original position when subjected to an external force. 
	// Under normal conditions, it slightly oscillates about the 0 cm reference position with an offset of approximately 0.2 cm. 
	// This offset is likely caused by the quantization of encoder pulse readings over a very short sampling period of 5 ms.
	// -> This optimal gain matrix K5 has been chosen as the main parameter set for LQR controller in the project.
	
	// K6 = [-30.0711  -33.2567  -48.384    -0.5627], deadband_pwm = 50, setpoint = 0.00, EMA Motor Alpha = 0.0375
    lqr->K1 = -40.5711f;
    lqr->K2 = -43.4328f;
    lqr->K3 = -48.8178f;			// -48.8178
    lqr->K4 = -0.5627f;

    lqr->pos_ref   = 0.0f;
    lqr->vel_ref   = 0.0f;
    lqr->theta_ref = 0.0f;

    lqr->max_voltage  = 12.0f;
    lqr->deadband_pwm = 80.0f; /* ~10% of 2000 ARR */
}

void LQR_Set_Gains(LQR_t* lqr, float k1, float k2, float k3, float k4)
{
    if (lqr == (void*)0)
    {
        return;
    }
    lqr->K1 = k1;
    lqr->K2 = k2;
    lqr->K3 = k3;
    lqr->K4 = k4;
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

float LQR_Compute(LQR_t* lqr, float p, float v, float theta, float omega)
{
    if (lqr == (void*)0)
    {
        return 0.0f;
    }

    /* Compute state error terms */
    float err_p     = p - lqr->pos_ref;
    float err_v     = v - lqr->vel_ref;
    float err_theta = theta - lqr->theta_ref;
    float err_omega = omega; /* Desired angular velocity is 0 */

    /* Control Law: u = - [ K1*err_p + K2*err_v + K3*err_theta + K4*err_omega ] */
    float u = -(lqr->K1 * err_p +
                lqr->K2 * err_v +
                lqr->K3 * err_theta +
                lqr->K4 * err_omega);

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

