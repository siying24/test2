/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TCS34725_ADDR          (0x29 << 1) // 7位地址 0x29 左移一位变成 0x52
#define TCS34725_COMMAND_BIT   0x80

#define TCS34725_ENABLE        0x00
#define TCS34725_ATIME         0x01
#define TCS34725_CONTROL       0x0F
#define TCS34725_ID            0x12
#define TCS34725_CDATAL        0x14 // Clear 通道低字节（后续依次为 R, G, B）

#define TCS34725_ENABLE_PON    0x01 // 开启内部振荡器
#define TCS34725_ENABLE_AEN    0x02 // 开启 RGBC ADC 采集
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
uint8_t rx_data;          // 存放串口接收到的单字节字符
char tx_buf[40];          // 存放准备发送的字符串缓冲区
int current_angle = 20;   // 初始角度设为 20 度

// 设置舵机角度并通过串口回传当前状态
void Servo_SetAngle(int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    current_angle = angle;

    uint32_t pulse = 500 + (uint32_t)((angle * 2000) / 180);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);

    // 格式化字符串并通过 USART1 发送到电脑
    sprintf(tx_buf, "Angle: %d deg (Pulse: %lu)\r\n", current_angle, pulse);
    HAL_UART_Transmit(&huart1, (uint8_t *)tx_buf, strlen(tx_buf), 100);
}

// 如果前面已经定义过 tx_buf 和 huart1，这里不需要重复定义，直接添加以下函数即可：
char color_tx_buf[64];

// 写单个寄存器
void TCS34725_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {TCS34725_COMMAND_BIT | reg, value};
    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDR, data, 2, 100);
}

// 读单个寄存器
uint8_t TCS34725_ReadReg(uint8_t reg)
{
    uint8_t cmd = TCS34725_COMMAND_BIT | reg;
    uint8_t val = 0;
    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDR, &cmd, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDR, &val, 1, 100);
    return val;
}

// 初始化 TCS34725
uint8_t TCS34725_Init(void)
{
    uint8_t id = TCS34725_ReadReg(TCS34725_ID);
    // TCS34725 的设备 ID 为 0x44，TCS34727 为 0x4D
    if (id != 0x44 && id != 0x4D)
    {
        return 0; // 未检测到传感器
    }

    // 设置积分时间: 0xEB 对应约 50ms (数值越小积分时间越长，灵敏度越高)
    TCS34725_WriteReg(TCS34725_ATIME, 0xEB);
    // 设置增益: 0x01 对应 4x 增益 (可选: 0x00=1x, 0x01=4x, 0x02=16x, 0x03=60x)
    TCS34725_WriteReg(TCS34725_CONTROL, 0x01);

    // 上电并开启 ADC
    TCS34725_WriteReg(TCS34725_ENABLE, TCS34725_ENABLE_PON);
    HAL_Delay(3);
    TCS34725_WriteReg(TCS34725_ENABLE, TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN);
    return 1;
}

// 一次性读取 C, R, G, B 四个通道的 16 位原始值
void TCS34725_GetRawData(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c)
{
    uint8_t cmd = TCS34725_COMMAND_BIT | TCS34725_CDATAL;
    uint8_t buf[8] = {0};

    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDR, &cmd, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDR, buf, 8, 100);

    *c = (uint16_t)(buf[1] << 8) | buf[0];
    *r = (uint16_t)(buf[3] << 8) | buf[2];
    *g = (uint16_t)(buf[5] << 8) | buf[4];
    *b = (uint16_t)(buf[7] << 8) | buf[6];
}

// 识别主颜色并通过串口发送 red / green / blue
typedef enum {
    COLOR_NONE  = 0,
    COLOR_RED   = 1,
    COLOR_GREEN = 2,
    COLOR_BLUE  = 3
} DetectedColor_t;

DetectedColor_t TCS34725_GetColor(uint8_t print_uart)
{
    uint16_t r, g, b, c;
    TCS34725_GetRawData(&r, &g, &b, &c);

    if (c < 50)
    {
        return COLOR_NONE;
    }

    float r_cal = (float)r;
    float g_cal = (float)g;
    float b_cal = (float)b * 1.25f;

    DetectedColor_t result = COLOR_NONE;

    if (r_cal > g_cal * 1.2f && r_cal > b_cal * 1.2f)
    {
        result = COLOR_RED;
        if (print_uart)
        {
            sprintf(color_tx_buf, "red   (R:%u G:%u B:%u C:%u)\r\n", r, g, b, c);
            HAL_UART_Transmit(&huart1, (uint8_t *)color_tx_buf, strlen(color_tx_buf), 100);
        }
    }
    else if (g_cal > r_cal * 1.15f && g_cal > b_cal * 1.15f)
    {
        result = COLOR_GREEN;
        if (print_uart)
        {
            sprintf(color_tx_buf, "green (R:%u G:%u B:%u C:%u)\r\n", r, g, b, c);
            HAL_UART_Transmit(&huart1, (uint8_t *)color_tx_buf, strlen(color_tx_buf), 100);
        }
    }
    else if (b_cal > r_cal * 1.15f && b_cal > g_cal * 1.15f)
    {
        result = COLOR_BLUE;
        if (print_uart)
        {
            sprintf(color_tx_buf, "blue  (R:%u G:%u B:%u C:%u)\r\n", r, g, b, c);
            HAL_UART_Transmit(&huart1, (uint8_t *)color_tx_buf, strlen(color_tx_buf), 100);
        }
    }

    return result;
}

void TCS34725_CheckAndSendColor(void)
{
    TCS34725_GetColor(1);
}

// 如果前面已有变量和函数，保留它们，直接追加下面这段：
char track_tx_buf[64];

// 读取 5 路 TCRT5000 状态并通过串口反馈
void TCRT5000_ReadAndSend(void)
{
    // 从左到右读取 5 路传感器电平 (0 或 1)
    uint8_t s1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7);
    uint8_t s2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);
    uint8_t s3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
    uint8_t s4 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
    uint8_t s5 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11);

    // 格式化输出 5 路状态，例如: Track: [0 0 1 0 0]
    sprintf(track_tx_buf, "Track: [%d %d %d %d %d]\r\n", s1, s2, s3, s4, s5);
    HAL_UART_Transmit(&huart1, (uint8_t *)track_tx_buf, strlen(track_tx_buf), 100);
}

// 控制左电机 (ENA=PA0/TIM2_CH1, IN1=PA2, IN2=PA3), speed 范围: -100 ~ 100
void Motor_Left_SetSpeed(int speed)
{
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0) // 正转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, speed);
    }
    else if (speed < 0) // 反转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, -speed);
    }
    else // 停止
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    }
}

// 控制右电机 (ENB=PA1/TIM2_CH2, IN3=PA4, IN4=PA5), speed 范围: -100 ~ 100
void Motor_Right_SetSpeed(int speed)
{
    if (speed > 100) speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0) // 正转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, speed);
    }
    else if (speed < 0) // 反转
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, -speed);
    }
    else // 停止
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    }
}

// 整车统一运动控制
void Car_Move(int left_speed, int right_speed)
{
    Motor_Left_SetSpeed(left_speed);
    Motor_Right_SetSpeed(right_speed);
}

void Car_Stop(void)
{
    Car_Move(0, 0);
}

// 保留你原有的变量和函数，追加以下模式定义与自动控制函数：

// ================= 精简版赛道控制 =================
typedef enum {
    MODE_MANUAL = 0,
    MODE_AUTO   = 1
} SystemMode_t;

SystemMode_t current_mode   = MODE_MANUAL;
uint8_t      target_branch  = 1;     // 目标球位：1=Red, 2=Blue, 3=Green
uint8_t      color_locked   = 0;     // 1 = 已锁定目标颜色
uint8_t      junction_count = 0;     // 已经过的左侧岔路口数量
uint8_t      in_branch      = 0;     // 1 = 已经拐进目标支路，正在冲向终点横杠

uint32_t     junction_cooldown = 0;  // 岔路口防重复计数冷却
uint32_t     branch_enter_tick = 0;  // 拐入支路时刻
uint32_t     white_start_tick  = 0;  // 全白计时（抗虚线干扰）
int          last_error        = 0;

// 手动发送 '1' / '2' / '3' 覆盖目标
void Set_Target_Manual_Override(uint8_t branch)
{
    target_branch = branch;
    color_locked  = 1;

    if (branch == 1)      HAL_UART_Transmit(&huart1, (uint8_t *)"Manual Target: BALL 1 (RED)\r\n", 29, 100);
    else if (branch == 2) HAL_UART_Transmit(&huart1, (uint8_t *)"Manual Target: BALL 2 (BLUE)\r\n", 30, 100);
    else if (branch == 3) HAL_UART_Transmit(&huart1, (uint8_t *)"Manual Target: BALL 3 (GREEN)\r\n", 31, 100);
}

// 'm' 键切换 Manual / Auto
void Toggle_Mode(void)
{
    if (current_mode == MODE_MANUAL)
    {
        junction_count    = 0;
        in_branch         = 0;
        junction_cooldown = 0;
        white_start_tick  = 0;
        last_error        = 0;
        current_mode      = MODE_AUTO;
        HAL_UART_Transmit(&huart1, (uint8_t *)"Switched to: AUTO\r\n", 19, 100);
    }
    else
    {
        current_mode = MODE_MANUAL;
        color_locked = 0;
        Car_Stop();
        HAL_UART_Transmit(&huart1, (uint8_t *)"Switched to: MANUAL\r\n", 21, 100);
    }
}

// 常规 11 档平滑循迹（自带虚线抗干扰 + 90°直角弯自适应）
void Follow_Line_Smooth(uint8_t s1, uint8_t s2, uint8_t s3, uint8_t s4, uint8_t s5, uint32_t now)
{
    uint8_t active_count = s1 + s2 + s3 + s4 + s5;
    int error = 0;

    if (active_count > 0)
    {
        white_start_tick = 0;
        int weighted_sum = (s1 * -4) + (s2 * -2) + (s3 * 0) + (s4 * 2) + (s5 * 4);
        error = weighted_sum / active_count;
        last_error = error;
    }
    else
    {
        if (white_start_tick == 0) white_start_tick = now;

        // 250ms 以内的短暂全白视为虚线间隙，保持直行；超过 250ms 视为急弯丢线，按最后方向强力找线
        if (now - white_start_tick < 250)
            error = 0;
        else
            error = (last_error < 0) ? -5 : ((last_error > 0) ? 5 : 0);
    }

    switch (error)
    {
        case 0:   Car_Move(55, 55);  break;
        case -1:  Car_Move(45, 58);  break;
        case -2:  Car_Move(32, 60);  break;
        case -3:  Car_Move(12, 62);  break;
        case -4:  Car_Move(-28, 65); break;
        case -5:  Car_Move(-48, 65); break;
        case 1:   Car_Move(58, 45);  break;
        case 2:   Car_Move(60, 32);  break;
        case 3:   Car_Move(62, 12);  break;
        case 4:   Car_Move(65, -28); break;
        case 5:   Car_Move(65, -48); break;
    }
}

// 自动模式主任务（每 20ms 执行一次）
void Auto_Task_Run(void)
{
    uint32_t now = HAL_GetTick();

    uint8_t s1 = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7)  == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t s2 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)  == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t s3 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1)  == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t s4 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t s5 = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET) ? 1 : 0;

    // 1. 地面扫描颜色锁定目标（未手动锁定时持续检测）
    if (!color_locked)
    {
        DetectedColor_t c = TCS34725_GetColor(0);
        if (c == COLOR_RED)
        {
            target_branch = 1;
            color_locked  = 1;
            HAL_UART_Transmit(&huart1, (uint8_t *)"Scanned: RED -> Target Ball 1\r\n", 31, 100);
        }
        else if (c == COLOR_BLUE)
        {
            target_branch = 2;
            color_locked  = 1;
            HAL_UART_Transmit(&huart1, (uint8_t *)"Scanned: BLUE -> Target Ball 2\r\n", 32, 100);
        }
        else if (c == COLOR_GREEN)
        {
            target_branch = 3;
            color_locked  = 1;
            HAL_UART_Transmit(&huart1, (uint8_t *)"Scanned: GREEN -> Target Ball 3\r\n", 33, 100);
        }
    }

    // 2. 如果已经拐入目标支路：走到底部横杠（>=4路同时压黑）即停车并切回 Manual
    if (in_branch)
    {
        // 刚拐弯的前 300ms 维持左转甩尾进支路，之后交回常规直线循迹
        if (now - branch_enter_tick < 300)
        {
            Car_Move(-45, 60);
            return;
        }

        // 压到支路尽头的横杠（4路或5路全黑）-> 到达终点！
        if ((s1 + s2 + s3 + s4 + s5) >= 4)
        {
            Car_Stop();
            current_mode = MODE_MANUAL;
            color_locked = 0;
            HAL_UART_Transmit(&huart1, (uint8_t *)"ARRIVED BALL! Switched to MANUAL.\r\n", 35, 100);
            return;
        }

        Follow_Line_Smooth(s1, s2, s3, s4, s5, now);
        return;
    }

    // 3. 常规巡线过程中数左侧 T 字岔路口（s1 && s2 && s3 同时变黑）
    // 注意：前半段只有两个右转弯（右侧压黑），不会触发左侧岔路口计数！
    if ((s1 && s2 && s3) && (now - junction_cooldown > 450))
    {
        junction_count++;
        junction_cooldown = now;

        char msg[36];
        sprintf(msg, "Left Junction #%d / Target #%d\r\n", junction_count, target_branch);
        HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);

        // 达到目标岔路口编号 -> 触发左转进支路！
        if (junction_count == target_branch)
        {
            in_branch         = 1;
            branch_enter_tick = now;
            Car_Move(-45, 60);
            return;
        }
    }

    // 如果经过非目标岔路口，强制直行冲过，防止被左侧黑线吸偏
    if ((s1 && s2) && (junction_count < target_branch))
    {
        Car_Move(55, 55);
    }
    else
    {
        Follow_Line_Smooth(s1, s2, s3, s4, s5, now);
    }
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // 1. 先启动 TIM1 PWM 输出
  __HAL_TIM_MOE_ENABLE(&htim1);
  Servo_SetAngle(current_angle);            // 2. 再设置初始 20 度

  // 开启 L298N 两侧电机的 PWM 调速输出
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    Car_Stop(); // 上电默认停车，防止小车乱跑

    if (TCS34725_Init())
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)"TCS34725 OK!\r\n", 14, 100);
    }
    else
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)"TCS34725 Error!\r\n", 17, 100);
    }

    HAL_UART_Transmit(&huart1, (uint8_t *)"Current Mode: MANUAL (Send 'm' to toggle)\r\n", 43, 100);

    uint32_t last_report_tick = 0; // 500ms 串口状态汇报定时器
    uint32_t last_auto_tick   = 0; // 20ms 自动控制周期定时器
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  // 1. 实时监听串口指令
	      if (HAL_UART_Receive(&huart1, &rx_data, 1, 10) == HAL_OK)
	      {
	          if (rx_data == 'm' || rx_data == 'M')
	          {
	              Toggle_Mode(); // 切换 Auto / Manual
	          }
	          else if (rx_data == '1')
	          {
	              Set_Target_Manual_Override(1); // 手动覆盖指定去 Ball 1
	          }
	          else if (rx_data == '2')
	          {
	              Set_Target_Manual_Override(2); // 手动覆盖指定去 Ball 2
	          }
	          else if (rx_data == '3')
	          {
	              Set_Target_Manual_Override(3); // 手动覆盖指定去 Ball 3
	          }
	          else if (current_mode == MODE_MANUAL)
	          {
	              if (rx_data == 'c' || rx_data == 'C')
	              {
	                  Servo_SetAngle(current_angle + 5);
	              }
	              else if (rx_data == 'o' || rx_data == 'O')
	              {
	                  Servo_SetAngle(current_angle - 5);
	              }
	              else if (rx_data == 'w' || rx_data == 'W')
	              {
	                  Car_Move(60, 60);
	                  HAL_UART_Transmit(&huart1, (uint8_t *)"Manual: Forward\r\n", 17, 100);
	              }
	              else if (rx_data == 's' || rx_data == 'S')
	              {
	                  Car_Move(-60, -60);
	                  HAL_UART_Transmit(&huart1, (uint8_t *)"Manual: Backward\r\n", 18, 100);
	              }
	              else if (rx_data == 'a' || rx_data == 'A')
	              {
	                  Car_Move(-55, 55);
	                  HAL_UART_Transmit(&huart1, (uint8_t *)"Manual: Left\r\n", 14, 100);
	              }
	              else if (rx_data == 'd' || rx_data == 'D')
	              {
	                  Car_Move(55, -55);
	                  HAL_UART_Transmit(&huart1, (uint8_t *)"Manual: Right\r\n", 15, 100);
	              }
	              else if (rx_data == 'x' || rx_data == 'X')
	              {
	                  Car_Stop();
	                  HAL_UART_Transmit(&huart1, (uint8_t *)"Manual: Stop\r\n", 14, 100);
	              }
	          }
	      }

	      // 2. 自动模式高速闭环控制（每 20ms 执行一次巡线决策）
	      if (current_mode == MODE_AUTO)
	      {
	          if (HAL_GetTick() - last_auto_tick >= 20)
	          {
	              last_auto_tick = HAL_GetTick();
	              Auto_Task_Run();
	          }
	      }

	      // 3. 定时串口状态回传（每 500ms 发送一次颜色与循迹数据）
	      if (HAL_GetTick() - last_report_tick >= 500)
	      {
	          last_report_tick = HAL_GetTick();
	          TCRT5000_ReadAndSend();
	      }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA2 PA3 PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB10 PB11 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
