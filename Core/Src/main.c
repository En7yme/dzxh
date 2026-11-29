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
#include "pid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    PAGE_SET = 0,   /* 模式二：按键调节转速 */
    PAGE_MON,      /* 模式一：只监视 */
    PAGE_PID,  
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
#define SPEED_MAX  5.5f         /* 按键设定上限（12V 空载约 5.55 rps） */
#define SPEED_STEP 0.5f         /* 每次按 0.5 rps */

#define ENC_CPR        1320.0f      /* 11PPR × 4倍频 × 30减速比 */

//PID=====================================
#define ENC_CPR        1320.0f      /* 11PPR × 4倍频 × 减速比30 */
#define CTRL_DT        0.01f        /* 100Hz */
#define CTRL_DIV       10           /* 1kHz / 10 = 100Hz */

#define PID_KP         120.0f       /* 起步参数，后面调 */
#define PID_KI         600.0f
#define PID_KD         0.0f

#define SPD_WIN  5                    /* 5 × 10ms = 50ms 窗口 */


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim4;

static volatile int8_t  g_key_step = 0;
static volatile uint8_t g_btn_flag = 0;
static PageId            g_page    = PAGE_SET;

/* ---- PID 相关 ---- */
static volatile CtrlMode g_mode   = MODE_MANUAL;
static volatile float    g_speed  = 0.0f;   /* 实际转速 rps（TIM3 中断更新） */
static volatile float    g_target = 0.0f;   /* PID 设定 rps */
static volatile float    g_out    = 0.0f;   /* 输出 0~1000 千分比 */
static uint16_t          g_duty   = 0;      /* 手动占空比 0~100 */
static PID_t             g_pid;             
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

static void Motor_SetDir(int8_t dir)//方向设定
{
    if (dir > 0) {
        HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(AIN1_PORT, AIN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_PORT, AIN2_PIN, GPIO_PIN_SET);
    }
}

/* permille: 0~1000 ↔ 0~100.0% */
static void Motor_WriteDuty(uint16_t permille)
{
    if (permille > 1000) permille = 1000;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3,
                          (uint32_t)permille * (htim4.Init.Period + 1) / 1000);
}
//==============================屏幕绘制========================================================
static void UI_Show(void)
{
    char line[32];
    uint8_t w;
    int32_t a100 = (int32_t)(fabsf(g_speed) * 100.0f + 0.5f);   /* 0.01 rps */

    OLED_NewFrame();

    sprintf(line, "%d/%d", (int)g_page + 1, PAGE_NUM);
    OLED_PrintASCIIString(108, 0, line, &afont8x6, OLED_COLOR_NORMAL);

    switch (g_page) {
    case PAGE_SET:
        OLED_PrintASCIIString(0,  0, "SET DUTY", &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "SET :%3d%%", g_duty);
        OLED_PrintASCIIString(0, 16, line, &afont12x6, OLED_COLOR_NORMAL);

        w = (uint8_t)(g_duty * 123 / 100);
        OLED_DrawRectangle(0, 32, 127, 12, OLED_COLOR_NORMAL);
        if (w >= 1) OLED_DrawFilledRectangle(2, 34, w, 8, OLED_COLOR_NORMAL);

        sprintf(line, "ACT %d.%02drps", (int)(a100 / 100), (int)(a100 % 100));
        OLED_PrintASCIIString(0, 50, line, &afont8x6, OLED_COLOR_NORMAL);
        break;

     case PAGE_MON: {
        int32_t a100 = (int32_t)(fabsf(g_speed) * 100.0f + 0.5f);
        int32_t o10  = (int32_t)(g_out / 10.0f + 0.5f);

        OLED_PrintASCIIString(0,  0, "SPEED", &afont12x6, OLED_COLOR_NORMAL);

        /* 大字号：3.05 */
        sprintf(line, "%d.%02d", (int)(a100 / 100), (int)(a100 % 100));
        OLED_PrintASCIIString(0, 14, line, &afont24x12, OLED_COLOR_NORMAL);
        /* 单位跟在后面 */
        OLED_PrintASCIIString(4 * 12 + 2, 26, "rps", &afont8x6, OLED_COLOR_NORMAL);

        sprintf(line, "DUTY:%3d%%", (int)o10);
        OLED_PrintASCIIString(0, 44, line, &afont12x6, OLED_COLOR_NORMAL);
        break;
    }

    case PAGE_PID: {                                   /* ★ 加花括号，允许声明局部变量 */
        int32_t s100 = (int32_t)(fabsf(g_target) * 100.0f + 0.5f);
        int32_t o10  = (int32_t)(g_out / 10.0f + 0.5f);

        OLED_PrintASCIIString(0,  0, "PID RUN", &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "SET :%d.%02d rps", (int)(s100 / 100), (int)(s100 % 100));
        OLED_PrintASCIIString(0, 16, line, &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "ACT :%d.%02d rps", (int)(a100 / 100), (int)(a100 % 100));
        OLED_PrintASCIIString(0, 32, line, &afont12x6, OLED_COLOR_NORMAL);
        sprintf(line, "DUTY :%3d%%", (int)o10);
        OLED_PrintASCIIString(0, 48, line, &afont8x6, OLED_COLOR_NORMAL);
        break;
    }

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



//===================PID控制============================================

//1kHz中断里
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint16_t last_cnt  = 0;
    static int32_t  acc       = 0;
    static int32_t  buf[SPD_WIN] = {0};
    static uint8_t  idx       = 0;
    static uint8_t  div       = 0;
    uint16_t cnt;
    int32_t  sum = 0;
    uint8_t  i;

    if (htim->Instance != TIM3) return;

    cnt = __HAL_TIM_GET_COUNTER(&htim2);
    acc += (int16_t)(cnt - last_cnt);
    last_cnt = cnt;

    if (++div < CTRL_DIV) return;
    div = 0;

    /* 每 10ms 推入一个样本，窗口保持最近 5 个 → 50ms 平均 */
    idx = (uint8_t)((idx + 1) % SPD_WIN);
    buf[idx] = acc;
    acc = 0;

    for (i = 0; i < SPD_WIN; i++) sum += buf[i];

    /* 50ms 窗口：1 个计数 = 0.0152 rps，比原来细 5 倍 */
    g_speed = (float)sum / (ENC_CPR * (CTRL_DT * SPD_WIN));

    if (g_mode == MODE_PID) {
        g_out = PID_Calc(&g_pid, g_target, g_speed, CTRL_DT);
    } else {
        g_out = (float)g_duty * 10.0f;
    }
    Motor_WriteDuty((uint16_t)(g_out + 0.5f));
}

static void Page_Enter(PageId p)
{
    if (p == PAGE_PID) {
        g_target = g_speed;              /* 设定值从当前转速起步 */
        PID_Preset(&g_pid, g_out);       /* 输出保持当前占空比，不跳变 */
        g_mode = MODE_PID;
    } else if (p == PAGE_SET) {
        g_mode = MODE_MANUAL;
        g_duty = (uint16_t)(g_out / 10.0f + 0.5f);   /* 把 PID 的输出接过手 */
    }
    g_page = p;
    UI_Show();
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
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(50);          /* MCU 比 OLED 上电快，必须等一下 */
  OLED_Init();
  Motor_Init();

  PID_Init(&g_pid, PID_KP, PID_KI, PID_KD, 0.0f, 1000.0f);
  Motor_SetDir(+1);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Base_Start_IT(&htim3);          /* 1kHz 时基 */
  Motor_WriteDuty(0);
  g_duty =0;
  UI_Show();
  uint32_t t_ui = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* ---------- 10Hz 刷屏（转速由 TIM3 中断持续更新） ---------- */
    if (HAL_GetTick() - t_ui >= 100) {
        t_ui = HAL_GetTick();
        UI_Show();
    }

    /* ---------- 编码器按键切页：走 Page_Enter，别直接改 g_page ---------- */
    if (g_btn_flag) {
        g_btn_flag = 0;
        Page_Enter((PageId)((g_page + 1) % PAGE_NUM));
    }

    /* ---------- KEY1/KEY2：两个平行分支 ---------- */
    int8_t step = Key_GetDelta();
    if (step != 0) {
        if (g_page == PAGE_SET) {
            int16_t d = (int16_t)g_duty + step * 10;
            if (d < 0)   d = 0;
            if (d > 100) d = 100;
            g_duty = (uint16_t)d;
            UI_Show();
        } else if (g_page == PAGE_PID) {
            float t = g_target + (float)step * SPEED_STEP;
            if (t < 0.0f) t = 0.0f;
            if (t > SPEED_MAX) t = SPEED_MAX;
            g_target = t;
            UI_Show();
        }
        /* MON 页：事件被取走但不响应，避免攒着 */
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
