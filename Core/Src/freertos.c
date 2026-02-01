/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"         // 标准输入输出，用于snprintf等函数
#include "string.h"        // 字符串操作函数
#include "stdlib.h"        // 标准库函数，如atoi
#include "usart.h"
#include "tim.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define RX_BUFFER_SIZE 128
extern uint8_t rx_buffer1[RX_BUFFER_SIZE];
/* 自定义数据结构定义 --------------------------------------------------------*/
/**
  * @brief  串口命令数据结构
  * @note   用于存储从串口接收到的命令
  */
typedef struct {
    char command[32];      // 命令字符串，最大32字节
    uint16_t length;       // 命令实际长度
} UART_Command_t;
/**
  * @brief  电机数据数据结构
  * @note   存储电机的状态信息
  */
typedef struct {
    float rpm;           // 当前实际转速（转/分）
    int32_t encoder_count; // 编码器累计计数值
    uint8_t direction;     // 电机方向：1=正转，0=反转/停止
    uint16_t target_rpm;   // 目标转速
} Motor_Data_t;

/**
  * @brief  串口消息数据结构
  * @note   用于串口发送队列的消息
  */
typedef struct {
    uint8_t data[64];         // 消息数据内容
    uint16_t length;       // 消息长度
} UART_Message_t;

/* 全局变量声明 --------------------------------------------------------------*/
Motor_Data_t motor_data = {0};      // 电机数据全局变量，初始化为0
volatile int32_t encoder_count = 0; // 编码器计数值（易失变量，防止编译器优化）

/* 串口接收中断相关变量 ------------------------------------------------------*/

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for uartRxTask */
osThreadId_t uartRxTaskHandle;
const osThreadAttr_t uartRxTask_attributes = {
  .name = "uartRxTask",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
/* Definitions for uartTxTask */
osThreadId_t uartTxTaskHandle;
const osThreadAttr_t uartTxTask_attributes = {
  .name = "uartTxTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for motorControlTas */
osThreadId_t motorControlTasHandle;
const osThreadAttr_t motorControlTas_attributes = {
  .name = "motorControlTas",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for encoderTask */
osThreadId_t encoderTaskHandle;
const osThreadAttr_t encoderTask_attributes = {
  .name = "encoderTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for uartRxQueueHandle */
osMessageQueueId_t uartRxQueueHandleHandle;
const osMessageQueueAttr_t uartRxQueueHandle_attributes = {
  .name = "uartRxQueueHandle"
};
/* Definitions for uartTxQueueHandle */
osMessageQueueId_t uartTxQueueHandleHandle;
const osMessageQueueAttr_t uartTxQueueHandle_attributes = {
  .name = "uartTxQueueHandle"
};
/* Definitions for motorCmdQueueHandle */
osMessageQueueId_t motorCmdQueueHandleHandle;
const osMessageQueueAttr_t motorCmdQueueHandle_attributes = {
  .name = "motorCmdQueueHandle"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Parse_Command(const char *command);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);
void StartTask05(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of uartRxQueueHandle */
  uartRxQueueHandleHandle = osMessageQueueNew (10, sizeof(UART_Message_t), &uartRxQueueHandle_attributes);

  /* creation of uartTxQueueHandle */
  uartTxQueueHandleHandle = osMessageQueueNew (10, sizeof(UART_Message_t), &uartTxQueueHandle_attributes);

  /* creation of motorCmdQueueHandle */
  motorCmdQueueHandleHandle = osMessageQueueNew (5, sizeof(Motor_Data_t), &motorCmdQueueHandle_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of uartRxTask */
  uartRxTaskHandle = osThreadNew(StartTask02, NULL, &uartRxTask_attributes);

  /* creation of uartTxTask */
  uartTxTaskHandle = osThreadNew(StartTask03, NULL, &uartTxTask_attributes);

  /* creation of motorControlTas */
  motorControlTasHandle = osThreadNew(StartTask04, NULL, &motorControlTas_attributes);

  /* creation of encoderTask */
  encoderTaskHandle = osThreadNew(StartTask05, NULL, &encoderTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
	 /* 创建启动消息 */
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);  // 启动TIM1 PWM输出
	HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL); // 启动TIM5编码器计数
    /* 9. 启动串口接收中断 */
	HAL_UART_Receive_DMA(&huart1,rx_buffer1,sizeof(rx_buffer1)-1); // 启动串口接收中断，每次接收1字节
    UART_Message_t init_msg = {0};  // 初始化消息结构体
    
    /* 格式化启动消息 */
	sprintf((char*)init_msg.data, "Motor Control System Started\r\nSend 'HELP' for command list\r\n");
//    snprintf(init_msg.data, sizeof(init_msg.data), 
//             "Motor Control System Started\r\n"
//             "Send 'HELP' for command list\r\n");    
    init_msg.length = strlen((char*)init_msg.data);  // 计算消息长度
    /* 将消息放入发送队列 */
    osMessageQueuePut(uartTxQueueHandleHandle, &init_msg, 0, 0);
	
  /* Infinite loop */
    for(;;)
    {	
    osDelay(1);
    }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the uartRxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
	UART_Message_t received_cmd;  // 接收命令结构体
  /* Infinite loop */
  for(;;)
  { /* 从接收队列获取命令，阻塞等待直到有命令到达 */
        if (osMessageQueueGet(uartRxQueueHandleHandle, &received_cmd, NULL, osWaitForever) == osOK) {
            /* 解析并执行命令 */
            Parse_Command((char*)received_cmd.data);
            
//            /* 发送命令确认消息 */
//            UART_Message_t ack_msg = {0};
//            snprintf((char*)ack_msg.data, sizeof(ack_msg.data), 
//                     "CMD OK: %s\r\n", received_cmd.command);
//            ack_msg.length = strlen((char*)ack_msg.data);
//            
//            /* 将确认消息放入发送队列 */
//            osMessageQueuePut(uartTxQueueHandleHandle, &ack_msg, 0, 0);
        }
    osDelay(5);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the uartTxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
	UART_Message_t tx_msg;  // 发送消息结构体   
    /* 任务无限循环 */
  /* Infinite loop */
  for(;;)
  {	
	  /* 从发送队列获取消息，阻塞等待直到有消息 */
        if (osMessageQueueGet(uartTxQueueHandleHandle, &tx_msg, NULL, osWaitForever) == osOK) {
            /* 通过HAL库发送数据，超时时间100ms */
            HAL_UART_Transmit(&huart1, tx_msg.data, tx_msg.length, 100);
			}
		osDelay(10);
	}
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the motorControlTas thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void *argument)
{
  /* USER CODE BEGIN StartTask04 */
  /* Infinite loop */
   int target_rpm = 0;    // 目标转速变量
    uint16_t pwm_duty = 0;     // PWM占空比变量
    /* 使能TB6612 standby引脚 */
HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET);  // 拉高STBY引脚使能TB6612
    /* 任务无限循环 */
    for (;;) {
        /* 尝试从电机命令队列获取目标转速（非阻塞方式） */
        if (osMessageQueueGet(motorCmdQueueHandleHandle, &target_rpm, NULL, 0) == osOK) {
            /* 根据目标转速设置电机方向和PWM占空比 */
            
            if (target_rpm > 0) {
                /* 正转控制 */
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_SET);   // AIN1 = HIGH
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_RESET); // AIN2 = LOW
                
                /* 计算PWM占空比：转速映射到0-999范围 */
                pwm_duty = target_rpm ;
//                /* 更新电机方向状态 */
//                motor_data.direction = 1;  // 1表示正转
            } else if (target_rpm < 0) {
                /* 反转控制 */
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_RESET);  // AIN1 = LOW
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET);   // AIN2 = HIGH 
                /* 计算PWM占空比（取绝对值） */
                pwm_duty = -target_rpm ;
//                /* 更新电机方向状态 */
//                motor_data.direction = 0;  // 0表示反转
            } else {
                /* 停止控制 */
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_RESET);  // AIN1 = LOW
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_RESET); // AIN2 = LOW
                
                pwm_duty = 0;  // PWM占空比为0
//                motor_data.direction = 0;  // 0表示停止
            }
            
            /* 设置PWM比较寄存器值，控制占空比 */
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_duty);
            
            /* 更新全局目标转速 */
            motor_data.target_rpm = target_rpm;
        }
        /* 任务延时10ms，控制循环频率 */
        osDelay(10);
    }
  /* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the encoderTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void *argument)
{
  /* USER CODE BEGIN StartTask05 */
	uint32_t last_encoder_count = 0;  // 上一次编码器计数值
    uint32_t last_time = 0;           // 上一次采样时间
//    uint32_t sample_interval = 100;   // 采样间隔100ms
    uint32_t current_time;            // 当前时间
    int32_t current_count;            // 当前编码器计数值
    int32_t pulse_count;              // 脉冲计数差
	HAL_TIM_Encoder_Start(&htim5,TIM_CHANNEL_1|TIM_CHANNEL_2);
  /* Infinite loop */
  for(;;)
  {current_time = HAL_GetTick();        // 获取当前系统时间（毫秒）
        current_count = __HAL_TIM_GetCounter(&htim5);  // 直接读取TIM5计数寄存器值
        
        /* 检查是否到达采样间隔时间 */
//        if (current_time - last_time >= sample_interval) {
            /* 计算脉冲数变化量 */
	  if(current_count>last_encoder_count){
            pulse_count = current_count - last_encoder_count;
			motor_data.direction=1;
	  }
	  if(current_count<last_encoder_count){
            pulse_count =  last_encoder_count- current_count;
		   motor_data.direction=2;
	  }
	   if(current_count==last_encoder_count){
            pulse_count = 0;
		   motor_data.direction=0;
		   
	  }
            /* 计算实际转速（RPM） */
            // 公式说明：每分钟转数 = (脉冲数 × 60000) ÷ (每转脉冲数 × 采样时间ms)
            // 假设编码器13线，4倍频，每转脉冲数 = 13 × 4 = 52
           motor_data.rpm = (pulse_count * 60000.0) / (52.0 * (current_time - last_time)*20.0);
            
            /* 更新编码器累计计数值 */
            motor_data.encoder_count = current_count;
            
            /* 保存本次采样值，用于下次计算 */
            last_encoder_count = current_count;
            last_time = current_time;
            
            /* 创建传感器数据消息 */
            UART_Message_t sensor_msg = {0};
            snprintf((char*)sensor_msg.data, sizeof(sensor_msg.data),
                    "SENSOR: RPM=%f, CNT=%d,DIR=%d\r\n",
                    motor_data.rpm,
                    motor_data.encoder_count,motor_data.direction);

            sensor_msg.length = strlen((char*)sensor_msg.data);
            
            /* 将传感器数据放入发送队列 */
            osMessageQueuePut(uartTxQueueHandleHandle, &sensor_msg, 0, 0);
//		}
    osDelay(50);
  }
  /* USER CODE END StartTask05 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
  * @brief  命令解析函数
  * @param  command: 要解析的命令字符串
  * @retval None
  * @note   解析串口接收到的命令，并执行相应操作
  */
void Parse_Command(const char *command) {
    int rpm_value = 0;  // 转速值临时变量
    
    /* 检查是否是设置转速命令 */
    if (strncmp(command, "RPM:", 4) == 0) {
        /* 提取转速数值 */
       if(sscanf(command, "RPM:%d", &rpm_value) == 1) {
        /* 转速范围限制（安全保护） */
        if (rpm_value > 1000) rpm_value = 1000;    // 最大正转1000RPM
        if (rpm_value < -1000) rpm_value = -1000;  // 最大反转1000RPM
        
        /* 将转速命令放入电机控制队列 */
        osMessageQueuePut(motorCmdQueueHandleHandle, &rpm_value, 0, 0);
	   }
//        /* 更新全局目标转速数据 */
//        motor_data.target_rpm = rpm_value;
    } 
    /* 检查是否是状态查询命令 */
    else if (strcmp(command, "STATUS") == 0) {
        /* 创建状态响应消息 */
        UART_Message_t status_msg = {0};
        snprintf((char*)status_msg.data, sizeof(status_msg.data),
                "STATUS: Target=%d, Actual=%f, Count=%d\r\n",
                motor_data.target_rpm,
                motor_data.rpm,
                motor_data.encoder_count);
        status_msg.length = strlen((char*)status_msg.data);
        
        /* 将状态消息放入发送队列 */
        osMessageQueuePut(uartTxQueueHandleHandle, &status_msg, 0, 0);
    } 
    /* 检查是否是紧急停止命令 */
    else if (strcmp(command, "STOP") == 0) {
        /* 发送停止命令到电机控制队列 */
        rpm_value = 0;
        osMessageQueuePut(motorCmdQueueHandleHandle, &rpm_value, 0, 0);
        /* 创建停止确认消息 */
        UART_Message_t stop_msg = {0};
        snprintf((char*)stop_msg.data, sizeof(stop_msg.data), "EMERGENCY STOP\r\n");
        stop_msg.length = strlen((char*)stop_msg.data);
        /* 将停止消息放入发送队列 */
        osMessageQueuePut(uartTxQueueHandleHandle, &stop_msg, 0, 0);
        
    } 
    /* 检查是否是帮助命令 */
    else if (strcmp(command, "HELP") == 0) {
        /* 创建帮助信息消息 */
        UART_Message_t help_msg = {0};
        snprintf((char*)help_msg.data, sizeof(help_msg.data),
                "====== Motor Control System Commands ======\r\n"
                "  RPM:<value>  Set motor speed (-1000 to 1000)\r\n"
                "  STATUS       Get current motor status\r\n"
                "  STOP         Emergency stop motor\r\n"
                "  HELP         Display this help message\r\n"
                "==========================================\r\n");
        help_msg.length = strlen((char*)help_msg.data);
        
        /* 将帮助消息放入发送队列 */
        osMessageQueuePut(uartTxQueueHandleHandle, &help_msg, 0, 0);
        
    } 
    /* 未知命令处理 */
    else {
        /* 创建未知命令响应消息 */
        UART_Message_t unknown_msg = {0};
        snprintf((char*)unknown_msg.data, sizeof(unknown_msg.data),
                "ERROR: Unknown command '%s'\r\n"
                "Type 'HELP' for available commands\r\n",
                command);
        unknown_msg.length = strlen((char*)unknown_msg.data);
        
        /* 将错误消息放入发送队列 */
        osMessageQueuePut(uartTxQueueHandleHandle, &unknown_msg, 0, 0);
    }
}


/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
