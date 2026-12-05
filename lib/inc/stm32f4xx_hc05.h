/**
 * @file        stm32f4xx_hc05.h
 * @author      Nguyen Hai Nam
 * @brief       HC-05 Bluetooth Module Driver (UART Bridge) for STM32F4xx
 * 
 * @details     This library provides an interface to communicate with an HC-05 
 *              Bluetooth module via USART2.
 * 
 *              Hardware Connections:
 *              - PA2 : USART2_TX (Connects to HC-05 RXD)
 *              - PA3 : USART2_RX (Connects to HC-05 TXD)
 *              - PA1 : HC05_EN   (KEY pin for AT mode / Data mode switching)
 * 
 *              Frame Structures:
 *              Format: `{Header}:{Data}\r\n`
 *              
 *              1. PC -> STM32 (Commands received):
 *                 - LQR gains: "LQR:K1=-7.071\r\n", "LQR:K2=-27.967\r\n", etc.
 *                 - Setpoint:  "SET:1.056\r\n" (balance setpoint angle in degrees)
 *                 - Joystick:  "J:vel,turn\r\n" (e.g. "J:75,-40\r\n", range [-100, 100])
 *                 - Direction: "DIR:FORWARD\r\n", "DIR:REVERSED\r\n", "DIR:LEFT\r\n",
 *                              "DIR:RIGHT\r\n", "DIR:NONE\r\n" (latched until STOP/NONE)
 *              2. STM32 -> PC (Data transmitted):
 *                 - IMU data: `IMU:Pitch,Roll,Ax,Ay,Az,Gx,Gy,Gz`
 *                   (e.g., "IMU:67.800,20.560,0.680,0.340,0.000,6.780,-9.560,-4.340\r\n")
 *                 - Acknowledgments: `ACK:OK\r\n` or `ACK:FAIL\r\n`
 * 
 * @note
 *   - The HC05_Init() function takes a pointer to an already-initialized USART_Handle_t instance:
 *     + If NULL is passed: The driver automatically initializes and uses the default USART2 peripheral 
 *       (9600 baud) and executes AT commands for configuration. GPIO pins (PA1, PA2, PA3) must still 
 *       be configured beforehand (e.g. via Pin_Config_HC05()).
 *     + If non-NULL is passed: The user MUST configure GPIO pins and initialize the USART peripheral 
 *       (via USART_Init()) externally beforehand. The driver will NOT call USART_Init() internally, 
 *       maintaining consistent initialization behavior across all lib modules (MPU6050, OLED, HC05).
 */
#ifndef STM32F4XX_HC05_H_
#define STM32F4XX_HC05_H_

#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_driver.h"
#include "stm32f4xx_queue_usart.h"

/** 
 * @brief  Maximum size of the RX buffer (bytes)
 * @note   Used for receiving data from HC-05
 */
#define HC05_RX_BUFFER_SIZE     128U

/** 
 * @brief  Maximum size of the TX buffer (bytes)
 * @note   Used for transmitting data to HC-05
 */
#define HC05_TX_BUFFER_SIZE     160U

/* ==================== LQR Structure Definitions ==================== */
typedef struct {
    float   K1;     /*!< Position gain (p) */
    float   K2;     /*!< Velocity gain (p_dot) */
    float   K3;     /*!< Angle gain (theta) */
    float   K4;     /*!< Angular velocity gain (theta_dot) */
    float   K5;     /*!< Integrated position gain (int_p) */
    float   K6;     /*!< Yaw angle gain (delta) */
    float   K7;     /*!< Yaw angular velocity gain (delta_dot) */
    uint8_t isNew;  /*!< Flag: 1 = new LQR parameters received, not yet consumed */
} HC05_LQR_t;

typedef struct {
    int8_t  velPercent;   /*!< Forward/backward velocity percentage [-100, 100]. */
    int8_t  turnPercent;  /*!< Angular velocity percentage [-100, 100]. */
    uint8_t isNew;        /*!< Flag: 1 = new control commands received, not yet consumed */
} HC05_Controller_t;

typedef struct {
    float   value;  /*!< Setpoint angle received from PC (degrees) */
    uint8_t isNew;  /*!< Flag: 1 = new setpoint received, not yet consumed */
} HC05_Setpoint_t;

/* ==================== HC-05 Telemetry Frame Structure ==================== */
typedef struct {
    float setpoint;      /*!< Mechanical balance equilibrium setpoint angle (degrees) */
    float x;             /*!< Chassis linear displacement (meters) */
    float x_dot;         /*!< Chassis linear velocity (m/s) */
    float theta;         /*!< Actual estimated pitch angle (degrees) */
    float theta_dot;     /*!< Actual pitch angular velocity (°/s) */
    float Va;            /*!< Longitudinal balance control voltage (Volts) */
    float delta_err_deg; /*!< Yaw / heading angle error (delta - yaw_ref) (degrees) */
    float delta_dot_dps; /*!< Yaw / heading angular velocity (°/s) */
    float V_yaw;         /*!< Differential yaw lock voltage (Volts) */
    float int_pos;       /*!< Accumulated position integral int(p - pos_ref) dt (m*s) */
    float pos_ref;       /*!< Reference linear position pos_ref (meters) */
    float vel_ref;       /*!< Ramped reference linear velocity vel_ref (m/s) */
    float err_pos;       /*!< Position tracking error (p - pos_ref) (meters) */
} HC05_Telemetry_t;

typedef struct {
    USART_Handle_t    usart;
    CommandQueue_t    queue;
    char              txBuffer[HC05_TX_BUFFER_SIZE];
    char              rxBuffer[HC05_RX_BUFFER_SIZE];
    volatile uint16_t rxReadPos;                     /*!< Software read cursor for circular DMA RX buffer */
    char              rxLineBuf[CMD_MAX_LEN];        /*!< Line accumulator across IDLE/HT/TC DMA events */
    uint8_t           rxLineIdx;                     /*!< Current write index in rxLineBuf */
    HC05_LQR_t        lqr;
    HC05_Setpoint_t   setpoint;
    HC05_Controller_t control;
} HC05_Device_t;

/**
 * @brief   Initialize the HC-05 module device structure and receive queue.
 * @param   dev         Pointer to HC05_Device_t instance.
 * @param   usartConfig Pointer to an ALREADY-INITIALIZED USART_Handle_t, or NULL.
 * @note    - If usartConfig is NULL: The driver automatically initializes the default 
 *            USART2 peripheral (9600 baud) and configures AT commands. GPIO pins (PA1, PA2, PA3) 
 *            must be configured beforehand (e.g. via Pin_Config_HC05()).
 *          - If usartConfig is provided: The user MUST configure GPIO pins and call USART_Init() 
 *            externally beforehand. The library will NOT re-initialize the USART peripheral.
 * @retval  None
 */
void HC05_Init(HC05_Device_t* dev, USART_Handle_t* usartConfig);

/**
 * @brief   Receive a frame from the HC-05 queue.
 * @details Pops a received message (if any) from the internal command queue.
 * @param   dev    Pointer to HC05_Device_t instance.
 * @param   buffer Pointer to the character array where the received string will be stored.
 * @note    User can pass NULL to buffer if no need to retrieve raw string.
 * @retval  uint8_t 1 (true) if a frame was successfully received, 0 (false) if queue is empty.
 */
uint8_t HC05_Receive_Frame(HC05_Device_t* dev, uint8_t* buffer);

/**
 * @brief   Send an acknowledgment (ACK) frame.
 * @details Sends "ACK:OK\r\n" or "ACK:FAIL\r\n" depending on the input parameter.
 * @param   dev  Pointer to HC05_Device_t instance.
 * @param   isOk 1 to send OK, 0 to send FAIL.
 * @retval  uint8_t The number of bytes successfully transmitted.
 */
uint8_t HC05_Send_ACK_Frame(HC05_Device_t* dev, uint8_t isOk);

/**
 * @brief   Send an IMU data frame.
 * @details Formats and sends Pitch, Roll, Accelerometer, and Gyroscope data.
 *          The frame format is: "IMU:targetAngle,pitch,ax,ay,az,gx,gy,gz\r\n"
 * @param   dev         Pointer to HC05_Device_t instance.
 * @param   targetAngle Target equilibrium angle (float).
 * @param   pitch       Pitch angle (float).
 * @param   ax          Accelerometer X-axis value (float).
 * @param   ay          Accelerometer Y-axis value (float).
 * @param   az          Accelerometer Z-axis value (float).
 * @param   gx          Gyroscope X-axis value (float).
 * @param   gy          Gyroscope Y-axis value (float).
 * @param   gz          Gyroscope Z-axis value (float).
 * @retval  uint8_t The number of bytes successfully transmitted.
 */
uint8_t HC05_Send_IMU_Frame(HC05_Device_t* dev, float targetAngle, float pitch, float ax, float ay, float az, float gx, float gy, float gz);

/**
 * @brief   Send a full 13-field Response/State telemetry frame from an HC05_Telemetry_t struct.
 * @details Frame format:
 *          "RESP:setpoint,x,x_dot,theta,theta_dot,Va,delta_err_deg,delta_dot_dps,V_yaw,int_pos,pos_ref,vel_ref,err_pos\r\n"
 * @param   dev   Pointer to HC05_Device_t instance.
 * @param   data  Pointer to HC05_Telemetry_t containing the telemetry snapshot to transmit.
 * @retval  uint8_t The number of bytes successfully transmitted (0 if DMA busy or invalid args).
 */
uint8_t HC05_Send_Response_Frame(HC05_Device_t* dev, const HC05_Telemetry_t* data);

/**
 * @brief   Send a raw AT command to the HC-05 module.
 * @details Transmits the provided string via USART without additional formatting.
 *          The command string should usually end with "\r\n".
 * @param   dev Pointer to HC05_Device_t instance.
 * @param   cmd Pointer to the null-terminated AT command string.
 * @retval  None
 */
void HC05_Send_AT_Command(HC05_Device_t* dev, const char* cmd);

/**
 * @brief   Get the latest received LQR tuning parameters (4-state legacy getter).
 * @details Copies the stored K1, K2, K3, K4 values into the provided pointers
 *          and clears the new parameter flag.
 * @param   dev Pointer to HC05_Device_t instance.
 * @param   K1  Pointer to store K1 value (can be NULL).
 * @param   K2  Pointer to store K2 value (can be NULL).
 * @param   K3  Pointer to store K3 value (can be NULL).
 * @param   K4  Pointer to store K4 value (can be NULL).
 * @retval  None
 */
void HC05_Get_LQR_Parameters(HC05_Device_t* dev, float* K1, float* K2, float* K3, float* K4);

/**
 * @brief   Get the latest received 7-state LQR v2 tuning parameters (K1..K7).
 * @details Copies the stored K1..K7 values into the provided pointers
 *          and clears the new parameter flag.
 * @param   dev Pointer to HC05_Device_t instance.
 * @param   K1  Pointer to store K1 value (can be NULL).
 * @param   K2  Pointer to store K2 value (can be NULL).
 * @param   K3  Pointer to store K3 value (can be NULL).
 * @param   K4  Pointer to store K4 value (can be NULL).
 * @param   K5  Pointer to store K5 value (can be NULL).
 * @param   K6  Pointer to store K6 value (can be NULL).
 * @param   K7  Pointer to store K7 value (can be NULL).
 * @retval  None
 */
void HC05_Get_LQR_V2_Parameters(HC05_Device_t* dev, float* K1, float* K2, float* K3, float* K4, float* K5, float* K6, float* K7);

/**
 * @brief   Check if new LQR tuning parameters have been received.
 * @details Returns 1 if an LQR parameter frame was parsed in the last received frame.
 * @param   dev Pointer to HC05_Device_t instance.
 * @retval  uint8_t 1 (true) if new LQR parameters are available, 0 (false) otherwise.
 */
uint8_t HC05_Is_LQR_Parameter_New(HC05_Device_t* dev);

/**
 * @brief   Check if a new motion/direction control command has been received.
 * @details Returns 1 if a control signal frame ("J:vel,turn" or "DIR:...") was parsed in the last received frame.
 * @param   dev Pointer to HC05_Device_t instance.
 * @retval  uint8_t 1 (true) if a new control command is available, 0 otherwise.
 */
uint8_t HC05_Is_Control_Command_New(HC05_Device_t* dev);

/**
 * @brief   Get the latest motion/direction control command signals.
 * @details Returns stored velocity and turning percentages [-100, 100] and clears the isNew flag.
 * @param   dev         Pointer to HC05_Device_t instance.
 * @param   velPercent  Pointer to store forward/backward velocity percentage [-100, 100].
 * @param   turnPercent Pointer to store turning percentage [-100, 100].
 * @retval  None
 */
void HC05_Get_Control_Command(HC05_Device_t* dev, int8_t* velPercent, int8_t* turnPercent);

/**
 * @brief   Check if a new setpoint has been received.
 * @details Returns 1 if a "SET:" frame was parsed in the last received frame.
 * @param   dev Pointer to HC05_Device_t instance.
 * @retval  uint8_t 1 (true) if a new setpoint is available, 0 (false) otherwise.
 */
uint8_t HC05_Is_Setpoint_New(HC05_Device_t* dev);

/**
 * @brief   Get the latest received setpoint value.
 * @details Returns the stored setpoint angle and clears the new setpoint flag.
 * @param   dev Pointer to HC05_Device_t instance.
 * @retval  float The setpoint angle in degrees.
 */
float HC05_Get_Setpoint(HC05_Device_t* dev);

/**
 * @brief   Interrupt service routine handler for HC-05 USART (IDLE line detection).
 * @details Handles receiving data and pushes complete frames into the queue on IDLE line detection.
 *          Call this function inside the USARTx_IRQHandler of the USART connected to HC-05.
 * @param   dev Pointer to HC05_Device_t instance.
 * @retval  None
 */
void HC05_IRQ_Handler(HC05_Device_t* dev);

/**
 * @brief   DMA Interrupt service routine for HC-05 TX (DMA1 Stream 6).
 * @details Call this function inside DMA1_Stream6_IRQHandler().
 * @param   dev Pointer to HC05_Device_t instance.
 */
void HC05_TX_DMA_IRQHandler(HC05_Device_t* dev);

/**
 * @brief   DMA Interrupt service routine for HC-05 RX (DMA1 Stream 5).
 * @details Call this function inside DMA1_Stream5_IRQHandler().
 * @param   dev Pointer to HC05_Device_t instance.
 */
void HC05_RX_DMA_IRQHandler(HC05_Device_t* dev);

#endif /* STM32F4XX_HC05_H_ */