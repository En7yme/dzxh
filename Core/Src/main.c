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
#include "i2c.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "font.h"
#include "oled.h"
#include "string.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    PAGE_SET = 0,   /* 模式二：按键调节转速 */
    PAGE_MON,       /* 模式一：只监视 */
    PAGE_NUM
} PageId;

typedef enum { MODE_MANUAL = 0, MODE_PID } CtrlMode;//PID
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define AIN1_PORT  GPIOB
#define AIN1_PIN   GPIO_PIN_1
#define AIN2_PORT  GPIOA
#define AIN2_PIN   GPIO_PIN_12
#define STBY_PORT  GPIOB
#define STBY_PIN   GPIO_PIN_3

#define BTN_PIN GPIO_PIN_15
#define KEY1_PIN   GPIO_PIN_12
#define KEY2_PIN   GPIO_PIN_13
#define KEY_GAP_MS 200      /* 消抖 + 长按连发间隔：越小连发越快 （没用了）*/

#define ENC_CPR        1320.0f      /* 11PPR × 4倍频 × 30减速比 */
#define SPD_PERIOD_MS  50           /* 采样周期 */

//PID=====================================
#define ENC_CPR        1320.0f      /* 11PPR × 4倍频 × 减速比30 */
#define CTRL_DT        0.01f        /* 100Hz */
#define CTRL_DIV       10           /* 1kHz / 10 = 100Hz */

#define PID_KP         120.0f       /* 起步参数，后面调 */
#define PID_KI         600.0f
#define PID_KD         0.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim4;

static int8_t  g_dir  = 0;
static uint8_t g_duty = 0;

static volatile int8_t g_key_step = 0;

static volatile uint8_t g_btn_flag = 0;   /* 编码器按键：请求切页 */
static PageId g_page = PAGE_SET;

static float    g_rps      = 0.0f;  /* 低通滤波后的输出轴转速 */
static uint16_t g_last_cnt = 0;
static uint32_t g_last_ms  = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//======================================电机控制===========================================
/* dir: +1 正转 / -1 反转 / 0 滑行停车；duty: 0~100 */
static void Motor_Init(void)
{
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);          /* 退出待机 */
}

static void Motor_Set(int8_t dir, uint8_t duty)
{
    if (duty > 100) duty = 100;
    g_dir = dir; g_duty = duty;

    if (duty == 0) {
      HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_RESET);
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
      return;
    }
    if (dir > 0) {
        HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3,
                          (uint32_t)duty * (htim4.Init.Period + 1) / 100);
    
}
//==============================屏幕绘制========================================================
static void UI_Show(void)
{
    char line[32];
    uint8_t w;
    int32_t r100 = (int32_t)(fabsf(g_rps) * 100.0f + 0.5f);   /* 0.01 rps */

    OLED_NewFrame();

    sprintf(line, "%d/%d", (int)g_page + 1, PAGE_NUM);
    OLED_PrintASCIIString(108, 0, line, &afont8x6, OLED_COLOR_NORMAL);

    switch (g_page) {
    case PAGE_SET:
        OLED_PrintASCIIString(0,  0, "SET SPEED", &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "SET :%3d%%", g_duty);
        OLED_PrintASCIIString(0, 16, line, &afont12x6, OLED_COLOR_NORMAL);

        w = (uint8_t)(g_duty * 123 / 100);
        OLED_DrawRectangle(0, 32, 127, 12, OLED_COLOR_NORMAL);
        if (w >= 1) OLED_DrawFilledRectangle(2, 34, w, 8, OLED_COLOR_NORMAL);

        sprintf(line, "SPEED %d.%02drps", (int)(r100 / 100), (int)(r100 % 100));
        OLED_PrintASCIIString(0, 50, line, &afont8x6, OLED_COLOR_NORMAL);
        break;

    case PAGE_MON:
        OLED_PrintASCIIString(0,  0, "SPEED", &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "SPEED :%d.%02d rps", (int)(r100 / 100), (int)(r100 % 100));
        OLED_PrintASCIIString(0, 16, line, &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "DUTY:%3d%%", g_duty);
        OLED_PrintASCIIString(0, 32, line, &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "DIR :%s", g_rps >= 0.0f ? "FWD" : "REV");
        OLED_PrintASCIIString(0, 48, line, &afont8x6, OLED_COLOR_NORMAL);
        break;

    default: break;
    }
    OLED_ShowFrame();
}

//============================按键逻辑===========================================================
/* 取走累计的按键步数：+n 表示 KEY1 按了 n 次，-n 表示 KEY2 */
static int8_t Key_GetDelta(void)
{
    int8_t v = g_key_step;
    g_key_step = 0;         /* 单字节读写，Cortex-M3 上是原子的 */
    return v;
}

/* 统一消抖：返回 1 表示这次边沿有效 */
static uint8_t Debounce(uint32_t *last)
{
    uint32_t now = HAL_GetTick();
    if ((now - *last) < 200) return 0;
    *last = now;
    return 1;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) //中断函数
{
    static uint32_t t1 = 0, t2 = 0, tb = 0;

    if (GPIO_Pin == KEY1_PIN)      { if (Debounce(&t1)) g_key_step++;  }
    else if (GPIO_Pin == KEY2_PIN) { if (Debounce(&t2)) g_key_step--;  }
    else if (GPIO_Pin == BTN_PIN)  { if (Debounce(&tb)) g_btn_flag = 1; }
}

//=========================测速=======================================================================

/* 每 50ms 调用一次；返回 1 表示刚更新过 */
static uint8_t Speed_Update(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt  = now - g_last_ms;

    if (dt < SPD_PERIOD_MS) return 0;

    uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim2);
    int16_t  d   = (int16_t)(cnt - g_last_cnt);
    g_last_cnt = cnt;
    g_last_ms  = now;

    float rps = (float)d * 1000.0f / ((float)dt * ENC_CPR);

    /* 一阶低通：显示不抖。0.75/0.25 约 200ms 跟随，想更稳就调 0.85/0.15 */
    g_rps = g_rps * 0.75f + rps * 0.25f;
    return 1;
}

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
  MX_TIM4_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(50);          /* 例程注释：MCU 比 OLED 上电快，必须等一下 */
  OLED_Init();
  Motor_Init();

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);          
  g_last_cnt = __HAL_TIM_GET_COUNTER(&htim2);
  g_last_ms  = HAL_GetTick();

  Motor_Set(+1, 50);        /* 上电：正转方向、占空比 50 */
  UI_Show();
  uint8_t ui_div = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    //测速
    if (Speed_Update()) {                 /* 20Hz 采样 */
        if (++ui_div >= 2) {              /* 10Hz 刷屏，省 I2C 带宽 */
            ui_div = 0;
            UI_Show();
        }
    }

    /* 切页：编码器按键 */
    if (g_btn_flag) {
        g_btn_flag = 0;
        g_page = (PageId)((g_page + 1) % PAGE_NUM);
        UI_Show();
    }

    /* 调转速：只在 SET 页生效 */
    int8_t step = Key_GetDelta();
    if (step != 0)
    {
        if (g_page == PAGE_SET) {
            int16_t s = (int16_t)g_duty + step * 10;
            if (s < 0)   s = 0;
            if (s > 100) s = 100;
            if ((uint8_t)s != g_duty) {
                g_duty = (uint8_t)s;
                Motor_Set(+1, g_duty);
                UI_Show();
            }
        }
        /* MON 页：按键取走但不响应，保证不会“攒着”到时乱跳 */
    }
    HAL_Delay(10);
  
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
