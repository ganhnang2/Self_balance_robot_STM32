/**
 * @file    stm32f4xx_hc05.c
 * @author  Nguyen Hai Nam
 * @brief   Source file for HC-05 Bluetooth Module Driver on STM32F4xx.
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

#include <stdlib.h>
#include "stm32f4xx_hc05.h"


static void HC05_Parse_Frame(HC05_Device_t* dev, uint8_t* buffer)
{
    if (dev == NULL || buffer == NULL)
    {
        return;
    }

    // Case 1: Receive message as LQR parameters (K1..K7)
    // Formats: "LQR:K1=-29.280\r\n", ..., "LQR:K5=-1.692\r\n", "LQR:K6=3.337\r\n", "LQR:K7=0.483\r\n"
    if (strncmp((char*)buffer, "LQR:K", 5) == 0)
    {
        char* p = (char*)buffer + 5;
        char idx = p[0];
        if (p[1] == '=')
        {
            float val = (float)atof(p + 2);
            uint8_t valid = 1;
            if (idx == '1') dev->lqr.K1 = val;
            else if (idx == '2') dev->lqr.K2 = val;
            else if (idx == '3') dev->lqr.K3 = val;
            else if (idx == '4') dev->lqr.K4 = val;
            else if (idx == '5') dev->lqr.K5 = val;
            else if (idx == '6') dev->lqr.K6 = val;
            else if (idx == '7') dev->lqr.K7 = val;
            else valid = 0;

            if (valid)
            {
                dev->lqr.isNew = 1;
                HC05_Send_ACK_Frame(dev, 1);
            }
            else
            {
                HC05_Send_ACK_Frame(dev, 0);
            }
        }
    }
    // Case 2: Computer sends a new balance setpoint angle
    // Format: "SET:1.056\r\n"  (setpoint in degrees, range [-10.0, +10.0])
    else if (strncmp((char*)buffer, "SET:", 4) == 0)
    {
        float val = (float)atof((char*)buffer + 4);

        // Validate range to guard against corrupted frames
        if (val >= -10.0f && val <= 10.0f)
        {
            dev->setpoint.value = val;
            dev->setpoint.isNew = 1;
            HC05_Send_ACK_Frame(dev, 1);
        }
        else
        {
            HC05_Send_ACK_Frame(dev, 0);
        }
    }
    // Case 3: Proportional control commands from the joystick
    // Format: "J:75,-40\r\n" (velPercent = 75, turnPercent = -40)
    else if (strncmp((char*)buffer, "J:", 2) == 0)
    {
        char* p = (char*)buffer + 2;
        int vel = atoi(p);
        p = strchr(p, ',');
        if (p != NULL)
        {
            int turn = atoi(p + 1);

            // Validate range to guard against corrupted frames
            if (vel > 100)  vel = 100;
            if (vel < -100) vel = -100;
            if (turn > 100)  turn = 100;
            if (turn < -100) turn = -100;

            dev->control.velPercent  = (int8_t)vel;
            dev->control.turnPercent = (int8_t)turn;
            dev->control.isNew = 1;
        }
    }
    // Case 4: Discrete latched direction commands from PC GUI
    // Formats: "DIR:FORWARD", "DIR:REVERSED", "DIR:LEFT", "DIR:RIGHT", "DIR:NONE" (or "DIR:STOP")
    // Motion stays active continuously until "DIR:NONE" / "DIR:STOP" (or a new command) is received.
    else if (strncmp((char*)buffer, "DIR:", 4) == 0)
    {
        const char* dir = (const char*)buffer + 4;
        uint8_t valid = 1;

        if (strcmp(dir, "FORWARD") == 0)
        {
            dev->control.velPercent  = 100;
            dev->control.turnPercent = 0;
        }
        else if (strcmp(dir, "REVERSED") == 0 || strcmp(dir, "BACKWARD") == 0)
        {
            dev->control.velPercent  = -100;
            dev->control.turnPercent = 0;
        }
        else if (strcmp(dir, "LEFT") == 0)
        {
            dev->control.velPercent  = 0;
            dev->control.turnPercent = -100;
        }
        else if (strcmp(dir, "RIGHT") == 0)
        {
            dev->control.velPercent  = 0;
            dev->control.turnPercent = 100;
        }
        else if (strcmp(dir, "NONE") == 0 || strcmp(dir, "STOP") == 0)
        {
            dev->control.velPercent  = 0;
            dev->control.turnPercent = 0;
        }
        else
        {
            valid = 0;
        }

        if (valid)
        {
            dev->control.isNew = 1;
            HC05_Send_ACK_Frame(dev, 1);
        }
        else
        {
            HC05_Send_ACK_Frame(dev, 0);
        }
    }
}

void HC05_Send_AT_Command(HC05_Device_t* dev, const char* cmd)
{
    if (dev == NULL || cmd == NULL)
    {
        return;
    }
    USART_Write(&dev->usart, (uint8_t*)cmd, strlen(cmd));
}

/**
 * @brief   Initialize the HC-05 module device structure and receive queue.
 * @param   dev         Pointer to HC05_Device_t instance.
 * @param   usartConfig Pointer to an ALREADY-INITIALIZED USART_Handle_t, or NULL.
 * @note    - If usartConfig is NULL: The driver automatically initializes default USART2 
 *            (9600 baud) and sends AT commands. GPIO pins (PA1, PA2, PA3) must be configured 
 *            beforehand (e.g., via Pin_Config_HC05()).
 *          - If usartConfig is provided: The user MUST configure GPIO pins and call USART_Init() 
 *            externally beforehand. The driver will NOT call USART_Init() internally.
 * @retval  None
 */
void HC05_Init(HC05_Device_t* dev, USART_Handle_t* usartConfig)
{
    if (dev == NULL)
    {
        return;
    }

    if (usartConfig == NULL)
    {
        // Configure default USART2 (GPIO pins PA1, PA2, PA3 configured via Pin_Config_HC05)
        RCC->APB1ENR |= (1 << RCC_APB1ENR_USART2EN_Pos);
        dev->usart.pUSARTx = USART2;
        dev->usart.config.baudrate = 115200;
        dev->usart.config.oversampling8 = 0;
        USART_Init(&dev->usart);
		USART2_DMA_Init(&dev->usart);
        
        // 4. Configure HC-05 module via AT commands
        // Pull KEY pin HIGH to enter AT command mode
        GPIOA->ODR |= (1 << GPIO_ODR_OD1_Pos);

        HC05_Send_AT_Command(dev, "AT\r\n");
        HC05_Send_AT_Command(dev, "AT+ROLE=0\r\n");
        HC05_Send_AT_Command(dev, "AT+NAME=HC-05\r\n");
        HC05_Send_AT_Command(dev, "AT+PSWD=123456\r\n");	
        HC05_Send_AT_Command(dev, "AT+UART=115200,0,0\r\n");
        HC05_Send_AT_Command(dev, "AT+RESET\r\n");

        // Pull KEY pin LOW to return to transparent data mode
        GPIOA->ODR &= ~(1 << GPIO_ODR_OD1_Pos);
    }
    else
    {
        // Use external USART configuration (GPIO and USART_Init() must be configured externally)
        dev->usart = *usartConfig;
    }
    
    // 5. Initialize internal queue and enable interrupt reception
    dev->queue.head = 0;
    dev->queue.tail = 0;
    dev->queue.count = 0;
    dev->control.velPercent = 0;
    dev->control.turnPercent = 0;
    dev->control.isNew = 0;
    dev->lqr.K1 = 0.0f;
    dev->lqr.K2 = 0.0f;
    dev->lqr.K3 = 0.0f;
    dev->lqr.K4 = 0.0f;
    dev->lqr.K5 = 0.0f;
    dev->lqr.K6 = 0.0f;
    dev->lqr.K7 = 0.0f;
    dev->lqr.isNew = 0;
    dev->setpoint.value = 0.0f;
    dev->setpoint.isNew = 0;
    dev->rxReadPos = 0;
    dev->rxLineIdx = 0;
    memset(dev->rxBuffer, 0, sizeof(dev->rxBuffer));
    memset(dev->rxLineBuf, 0, sizeof(dev->rxLineBuf));
    USART_Read_Circular_DMA(&dev->usart, (uint8_t*)dev->rxBuffer, HC05_RX_BUFFER_SIZE);
}

uint8_t HC05_Send_ACK_Frame(HC05_Device_t* dev, uint8_t isOk)
{
    if (dev == NULL)
    {
        return 0;
    }

    // Guard: wait with timeout if a background DMA telemetry transmission is active
    uint32_t timeout = 50000U;
    while (USART_Get_State(&dev->usart, USART_TX_MODE) == USART_STATE_BUSY && --timeout);

    const char *msg = isOk ? "ACK:OK\r\n" : "ACK:FAIL\r\n";
    uint32_t len    = isOk ? 8U : 10U;
    USART_Write_DMA(&dev->usart, (uint8_t*)msg, len);
    return (uint8_t)len;
}

uint8_t HC05_Send_IMU_Frame(HC05_Device_t* dev, float targetAngle, float pitch, float ax, float ay, float az, float gx, float gy, float gz)
{
    if (dev == NULL)
    {
        return 0;
    }

    // Non-blocking DMA: If previous DMA transmission is still ongoing, skip this frame
    // to prevent buffer corruption and eliminate CPU blocking
    if (USART_Get_State(&dev->usart, USART_TX_MODE) == USART_STATE_BUSY)
    {
        return 0;
    }

    uint8_t state = 0;
    int len = snprintf(dev->txBuffer, (size_t)HC05_TX_BUFFER_SIZE, "IMU:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n", targetAngle, pitch, ax, ay, az, gx, gy, gz);
    
    if (len > 0 && (uint32_t)len < HC05_TX_BUFFER_SIZE)
    {
        USART_Write_DMA(&dev->usart, (uint8_t*)dev->txBuffer, (uint32_t)len);
        state = (uint8_t)len;
    }
    
    return state;
}

uint8_t HC05_Send_Response_Frame(HC05_Device_t* dev, const HC05_Telemetry_t* data)
{
    if (dev == NULL || data == NULL)
    {
        return 0;
    }

    // Non-blocking DMA: If previous DMA transmission is still ongoing, skip this frame
    // to prevent buffer corruption and eliminate CPU blocking
    if (USART_Get_State(&dev->usart, USART_TX_MODE) == USART_STATE_BUSY)
    {
        return 0;
    }

    uint8_t state = 0;
    int len = snprintf(dev->txBuffer, (size_t)HC05_TX_BUFFER_SIZE,
                       "RESP:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.4f,%.3f,%.3f,%.4f\r\n",
                       data->setpoint, data->x, data->x_dot,
                       data->theta, data->theta_dot, data->Va,
                       data->delta_err_deg, data->delta_dot_dps, data->V_yaw,
                       data->int_pos, data->pos_ref, data->vel_ref, data->err_pos);
    
    if (len > 0 && (uint32_t)len < HC05_TX_BUFFER_SIZE)
    {
        USART_Write_DMA(&dev->usart, (uint8_t*)dev->txBuffer, (uint32_t)len);
        state = (uint8_t)len;
    }
    
    return state;
}

uint8_t HC05_Receive_Frame(HC05_Device_t* dev, uint8_t* buffer)
{
    if (dev == NULL)
    {
        return false;
    }

    char temp_buf[CMD_MAX_LEN];
    char* target = (buffer != NULL) ? (char*)buffer : temp_buf;

    if (Queue_Pop_Cmd(&dev->queue, target) == true)
    {
        dev->lqr.isNew = 0;
        dev->setpoint.isNew = 0;
        dev->control.isNew = 0;

        HC05_Parse_Frame(dev, (uint8_t*)target);
        return true;
    }

    return false;
}

void HC05_Get_LQR_Parameters(HC05_Device_t* dev, float* K1, float* K2, float* K3, float* K4)
{
    if (dev == NULL)
    {
        return;
    }

    if (K1 != NULL) *K1 = dev->lqr.K1;
    if (K2 != NULL) *K2 = dev->lqr.K2;
    if (K3 != NULL) *K3 = dev->lqr.K3;
    if (K4 != NULL) *K4 = dev->lqr.K4;

    dev->lqr.isNew = 0;
}

void HC05_Get_LQR_V2_Parameters(HC05_Device_t* dev, float* K1, float* K2, float* K3, float* K4, float* K5, float* K6, float* K7)
{
    if (dev == NULL)
    {
        return;
    }

    if (K1 != NULL) *K1 = dev->lqr.K1;
    if (K2 != NULL) *K2 = dev->lqr.K2;
    if (K3 != NULL) *K3 = dev->lqr.K3;
    if (K4 != NULL) *K4 = dev->lqr.K4;
    if (K5 != NULL) *K5 = dev->lqr.K5;
    if (K6 != NULL) *K6 = dev->lqr.K6;
    if (K7 != NULL) *K7 = dev->lqr.K7;

    dev->lqr.isNew = 0;
}

uint8_t HC05_Is_LQR_Parameter_New(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return 0;
    }
    return dev->lqr.isNew;
}

uint8_t HC05_Is_Control_Command_New(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return 0;
    }
    return dev->control.isNew;
}

void HC05_Get_Control_Command(HC05_Device_t* dev, int8_t* velPercent, int8_t* turnPercent)
{
    if (dev == NULL)
    {
        return;
    }

    if (velPercent != NULL)
    {
        *velPercent = dev->control.velPercent;
    }
    if (turnPercent != NULL)
    {
        *turnPercent = dev->control.turnPercent;
    }
    dev->control.isNew = 0;
}

uint8_t HC05_Is_Setpoint_New(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return 0;
    }
    return dev->setpoint.isNew;
}

float HC05_Get_Setpoint(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return 0.0f;
    }
    dev->setpoint.isNew = 0;
    return dev->setpoint.value;
}

/**
 * @brief   	Internal helper for processing received frames.
 * @details 	Drains newly arrived bytes from the circular DMA RX buffer into the command queue.
 * @note
 * 1. Safe to call from both USART2_IRQHandler (IDLE) and DMA1_Stream5_IRQHandler (HT/TC) since both
 *    share the exact same NVIC preemption priority (NVIC_PRIO_HC05_BLUETOOTH_RX) and never preempt each other.
 * 2. Uses a two-pointer technique:
 *    - writePos: Tracks the current write index updated by DMA.
 *    - readPos:  Reads each byte sequentially until reaching writePos.
 */
static void HC05_Process_RX_DMA(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return;
    }
	
    uint16_t dma_remaining = (uint16_t)DMA1_Stream5->NDTR;
    uint16_t writePos = (uint16_t)(HC05_RX_BUFFER_SIZE - dma_remaining);
    if (writePos >= HC05_RX_BUFFER_SIZE)
    {
        writePos = 0;
    }

    while (dev->rxReadPos != writePos)
    {
        char c = dev->rxBuffer[dev->rxReadPos];
        dev->rxReadPos++;
        if (dev->rxReadPos >= HC05_RX_BUFFER_SIZE)
        {
            dev->rxReadPos = 0;
        }

        if (c == '\n')
        {
            // Frame terminator detected -> push completed command line to queue
            if (dev->rxLineIdx > 0)
            {
                dev->rxLineBuf[dev->rxLineIdx] = '\0';
                Queue_Push_Cmd(&dev->queue, dev->rxLineBuf);
                dev->rxLineIdx = 0;
            }
        }
        else if (c != '\r' && c != '\0')
        {
            if (dev->rxLineIdx < (CMD_MAX_LEN - 1))
            {
                dev->rxLineBuf[dev->rxLineIdx++] = c;
            }
            else
            {
                // Avoid buffer overflow if a long invalid string contains no '\n'
                dev->rxLineIdx = 0;
            }
        }
    }
}

// This handler must be invoked inside the corresponding USART IRQHandler by the application
void HC05_IRQ_Handler(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return;
    }

    uint8_t isIdle = ((dev->usart.pUSARTx->SR & (1 << USART_SR_IDLE_Pos)) &&
                      (dev->usart.pUSARTx->CR1 & (1 << USART_CR1_IDLEIE_Pos))) ? 1U : 0U;

    USART_IRQHandling(&dev->usart);

    if (isIdle)
    {
        HC05_Process_RX_DMA(dev);
    }
}

// This handler must be invoked inside DMA1_Stream6_IRQHandler (TX DMA)
void HC05_TX_DMA_IRQHandler(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return;
    }

    USART2_TX_DMA_IRQHandling(&dev->usart);
}

// This handler must be invoked inside DMA1_Stream5_IRQHandler (RX DMA)
void HC05_RX_DMA_IRQHandler(HC05_Device_t* dev)
{
    if (dev == NULL)
    {
        return;
    }

    USART2_RX_DMA_IRQHandling(&dev->usart);
    HC05_Process_RX_DMA(dev);
}