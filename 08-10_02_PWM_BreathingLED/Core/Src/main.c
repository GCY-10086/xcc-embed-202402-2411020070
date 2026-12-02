/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   ??4  PWM ??????????
  *          TIM10_CH1(PB8) ?? 10 kHz PWM,ARR = 799,CCR1 = 0~800 ?? 0~100% ??
  *          TIM6 ?? 1 ms ???????;EXTI0(PE0) ?????????
  *
  *  ?????????CubeMX ??? "Generate peripheral initialization as a pair
  *   of .c/.h files":?????? tim.c / gpio.c ?,?? htim6 / htim10 ??
  *   tim.c ??,?? main.c ??????????? MX_TIMx_Init,???
  *   "L6200E: Symbol htim6 multiply defined (by tim.o and main.o)"?
  *   ???? include tim.h / gpio.h ?????
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  LED_MODE_FIXED = 0,   /* ?????(4 ?) */
  LED_MODE_BLINK,       /* 500 ms ????   */
  LED_MODE_BREATH,      /* ??              */
  LED_MODE_NUM
} led_mode_t;

typedef enum
{
  KEY_KS_UP = 0,        /* ????     */
  KEY_KS_DEBOUNCE_DOWN, /* ?????   */
  KEY_KS_DOWN,          /* ????     */
  KEY_KS_DEBOUNCE_UP    /* ?????   */
} key_state_t;

typedef enum
{
  KEY_ACT_NONE = 0,
  KEY_ACT_SHORT,        /* ??:???     */
  KEY_ACT_LONG          /* ??:????? */
} key_act_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- ????:CubeMX ?? PE0 ??? KEY ??? main.h ???? ---- */
#ifndef KEY_Pin
#define KEY_Pin            GPIO_PIN_0
#define KEY_GPIO_Port      GPIOE
#endif

/* ---- PWM ????? ---- */
#define PWM_PERIOD         800u    /* CCR ??? = ARR+1,CCR 0~800 <-> ?? 0~100% */
#define BLINK_HALF_MS      500u    /* ??:500 ms ???? => ????? 1 s */
#define BREATH_PERIOD_MS   2000u   /* ???????:2000 = 2s ???;4000 = 4s ??? */
#define BREATH_UPDATE_MS   10u     /* ??????,?? 10 ms(?? TIM6 ? 1 ms ??) */
#define BREATH_STEPS       (BREATH_PERIOD_MS / 2u / BREATH_UPDATE_MS)  /* ??????? 100 / 200 */
#define BREATH_STEP_CCR    (PWM_PERIOD / BREATH_STEPS)                 /* ???? 8 / 4 */

/* ---- ???? ---- */
#define KEY_DEBOUNCE_MS    20u     /* ???? */
#define KEY_LONG_MS        2000u   /* ?????? */

/* ---- ???????? 4 ???? ---- */
#define FIXED_LEVEL_NUM    4u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* ??:htim6 / htim10 ? tim.c ??,??????,?????? */
/* USER CODE BEGIN PV */
/* ---------- ????????:volatile ??????,?????? ---------- */
static volatile uint32_t s_ms_tick = 0u;   /* TIM6 ? 1 ms +1   */
static volatile uint32_t s_key_evt = 0u;   /* EXTI0 ?????? */

/* ---------- ??????? ---------- */
static key_state_t s_ks        = KEY_KS_UP;
static uint32_t    s_ks_t0     = 0u;       /* ????????(ms) */
static uint8_t     s_long_done = 0u;       /* ??????????? */

static led_mode_t  s_mode      = LED_MODE_FIXED;
static uint8_t     s_fixed_idx = FIXED_LEVEL_NUM - 1u;  /* ??????? -> ?? */
static uint32_t    s_t_phase   = 0u;       /* ??/????????? */
static int32_t     s_ccr       = 0;        /* ??????? */
static int8_t      s_dir       = 1;        /* ????:+1 ??,-1 ?? */

static const uint16_t k_fixed[FIXED_LEVEL_NUM] = {200u, 400u, 600u, 800u};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void        timers_align_clock(void);
static void        tim10_force_pwm_channel(void);
static void        led_write(uint32_t ccr);
static void        led_apply_mode(void);
static void        led_task(uint32_t now);
static uint8_t     key_is_down(void);
static key_act_t   key_scan(uint32_t now);
static void        app_switch_mode(void);
static void        app_long_press(void);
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
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals
     (MX_GPIO_Init / MX_TIM6_Init / MX_TIM10_Init ????? gpio.c / tim.c ???) */
  MX_GPIO_Init();
  MX_TIM6_Init();
  MX_TIM10_Init();

  /* USER CODE BEGIN 2 */
  timers_align_clock();        /* ??:TIM6 = 1 ms,TIM10 = 10 kHz + ARR 799 */
  tim10_force_pwm_channel();   /* ??:PWM1 + ???(CCR ?? = ??),???? PB8 ?? */
  led_apply_mode();            /* ???????? = ?? */
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t   now;
    uint32_t   evt;
    uint32_t   primask;
    key_act_t  act;

    now = s_ms_tick;

    /* 1) ?????????:????,??? ISR ???????? */
    primask = __get_PRIMASK();
    __disable_irq();
    evt = s_key_evt;
    s_key_evt = 0u;
    __set_PRIMASK(primask);

    /* 2) ?????"?????",??????????? 1 ms ???? */
    if ((evt != 0u) && (s_ks == KEY_KS_UP))
    {
      s_ks    = KEY_KS_DEBOUNCE_DOWN;
      s_ks_t0 = now;
    }

    act = key_scan(now);
    if (act == KEY_ACT_SHORT)
    {
      app_switch_mode();      /* ??:????? */
    }
    else if (act == KEY_ACT_LONG)
    {
      app_long_press();       /* ??:???????,????? */
    }

    /* 3) ?????????,??????,??????? */
    led_task(s_ms_tick);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */
/* ==========================================================================
 *  A. ??:?????,??????,???????
 * ========================================================================== */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == KEY_Pin)
  {
    s_key_evt++;              /* ????:?????????????? */
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    s_ms_tick++;              /* 1 ms ?????? */
  }
}

/* ==========================================================================
 *  B. ?"????"????/??,?? 10 kHz + ARR 799 ? 1 ms ??
 * ========================================================================== */
static void timers_align_clock(void)
{
  RCC_ClkInitTypeDef clkcfg;
  uint32_t latency;
  uint32_t timclk;
  uint32_t div;

  HAL_RCC_GetClockConfig(&clkcfg, &latency);

  /* ---- TIM6:1 MHz ?? + ARR 999 -> 1 ms ---- */
  timclk = HAL_RCC_GetPCLK1Freq();
  if (clkcfg.APB1CLKDivider != RCC_HCLK_DIV1)
  {
    timclk *= 2u;                            /* APB1 ???1 ?????? ×2:42 MHz -> 84 MHz */
  }
  div = timclk / 1000000u;                   /* 84 MHz -> 84 */
  if (div == 0u)
  {
    div = 1u;
  }
  __HAL_TIM_SET_PRESCALER(&htim6, div - 1u);        /* PSC = 83 */
  __HAL_TIM_SET_AUTORELOAD(&htim6, 1000u - 1u);     /* ARR = 999 */
  __HAL_TIM_SET_COUNTER(&htim6, 0u);

  /* ---- TIM10:8 MHz ?? + ARR 799 -> 10 kHz ---- */
  timclk = HAL_RCC_GetPCLK2Freq();
  if (clkcfg.APB2CLKDivider != RCC_HCLK_DIV1)
  {
    timclk *= 2u;                            /* APB2 ???1 ?????? ×2:84 MHz -> 168 MHz */
  }
  div = (timclk + 4000000u) / (PWM_PERIOD * 10000u);  /* 168 MHz -> 21(PSC = 20) */
  if (div == 0u)
  {
    div = 1u;
  }
  __HAL_TIM_SET_PRESCALER(&htim10, div - 1u);
  __HAL_TIM_SET_AUTORELOAD(&htim10, PWM_PERIOD - 1u);  /* ARR = 799 */
  __HAL_TIM_SET_COUNTER(&htim10, 0u);
}

/* ?? PWM1 + ???:CCR1 ?? -> ??????? -> ??? LED ?? */
static void tim10_force_pwm_channel(void)
{
  TIM_OC_InitTypeDef sOc = {0};

  sOc.OCMode     = TIM_OCMODE_PWM1;
  sOc.Pulse      = 0u;
  sOc.OCPolarity = TIM_OCPOLARITY_LOW;
  sOc.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sOc, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ==========================================================================
 *  C. LED ?????
 * ========================================================================== */
static void led_write(uint32_t ccr)
{
  if (ccr > PWM_PERIOD)
  {
    ccr = PWM_PERIOD;
  }
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr);
}

/* ???????????,??"??????????" */
static void led_apply_mode(void)
{
  switch (s_mode)
  {
    case LED_MODE_FIXED:
      led_write(k_fixed[s_fixed_idx]);
      break;

    case LED_MODE_BLINK:
      s_ccr     = (int32_t)PWM_PERIOD;      /* ?? */
      s_t_phase = s_ms_tick;
      led_write((uint32_t)s_ccr);
      break;

    case LED_MODE_BREATH:
    default:
      s_ccr     = 0;                        /* ?????,??? */
      s_dir     = 1;
      s_t_phase = s_ms_tick;
      led_write(0u);
      break;
  }
}

/* ?????????(???,???????) */
static void led_task(uint32_t now)
{
  switch (s_mode)
  {
    case LED_MODE_FIXED:
      break;                                /* ????,???? */

    case LED_MODE_BLINK:
      if ((now - s_t_phase) >= BLINK_HALF_MS)
      {
        s_t_phase += BLINK_HALF_MS;         /* ????,?????????? */
        s_ccr = (s_ccr == 0) ? (int32_t)PWM_PERIOD : 0;
        led_write((uint32_t)s_ccr);
      }
      break;

    case LED_MODE_BREATH:
    default:
      if ((now - s_t_phase) >= BREATH_UPDATE_MS)
      {
        s_t_phase += BREATH_UPDATE_MS;
        s_ccr += (int32_t)s_dir * (int32_t)BREATH_STEP_CCR;

        if (s_ccr >= (int32_t)PWM_PERIOD)   /* ??:?? */
        {
          s_ccr = (int32_t)PWM_PERIOD;
          s_dir = -1;
        }
        else if (s_ccr <= 0)                /* ??:?? */
        {
          s_ccr = 0;
          s_dir = 1;
        }
        led_write((uint32_t)s_ccr);
      }
      break;
  }
}

/* ==========================================================================
 *  D. ??:????? + ??/????
 * ========================================================================== */
static uint8_t key_is_down(void)
{
  /* PE0 ????,??????? */
  return (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1u : 0u;
}

static key_act_t key_scan(uint32_t now)
{
  switch (s_ks)
  {
    case KEY_KS_UP:
    default:
      break;                                  /* ??????? */

    case KEY_KS_DEBOUNCE_DOWN:
      if ((now - s_ks_t0) < KEY_DEBOUNCE_MS)
      {
        break;
      }
      if (key_is_down())                      /* ???? */
      {
        s_ks        = KEY_KS_DOWN;
        s_ks_t0     = now;
        s_long_done = 0u;
      }
      else                                    /* ??,?? */
      {
        s_ks = KEY_KS_UP;
      }
      break;

    case KEY_KS_DOWN:
      if ((s_long_done == 0u) && ((now - s_ks_t0) >= KEY_LONG_MS))
      {
        s_long_done = 1u;
        return KEY_ACT_LONG;                  /* ??????,?????? */
      }
      if (!key_is_down())
      {
        s_ks    = KEY_KS_DEBOUNCE_UP;
        s_ks_t0 = now;
      }
      break;

    case KEY_KS_DEBOUNCE_UP:
      if ((now - s_ks_t0) < KEY_DEBOUNCE_MS)
      {
        break;
      }
      if (!key_is_down())                     /* ???? */
      {
        s_ks = KEY_KS_UP;
        if (s_long_done == 0u)
        {
          return KEY_ACT_SHORT;               /* ???? -> ?? */
        }
      }
      else                                    /* ????,????? */
      {
        s_ks = KEY_KS_DOWN;
      }
      break;
  }
  return KEY_ACT_NONE;
}

static void app_switch_mode(void)
{
  s_mode = (led_mode_t)((uint32_t)s_mode + 1u);
  if (s_mode >= LED_MODE_NUM)
  {
    s_mode = LED_MODE_FIXED;
  }
  led_apply_mode();
}

static void app_long_press(void)
{
  if (s_mode != LED_MODE_FIXED)               /* ????????????? */
  {
    s_mode = LED_MODE_FIXED;
  }
  s_fixed_idx = (uint8_t)((s_fixed_idx + 1u) % FIXED_LEVEL_NUM);
  led_apply_mode();
}
/* USER CODE END 4 */

/**
  * @brief System Clock Configuration  (HSE 8 MHz -> HCLK 168 MHz)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM       = 8;
  RCC_OscInitStruct.PLL.PLLN       = 336;
  RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ       = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                   | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;   /* PCLK1 = 42 MHz -> TIM6 ?? 84 MHz  */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;   /* PCLK2 = 84 MHz -> TIM10 ?? 168 MHz */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
