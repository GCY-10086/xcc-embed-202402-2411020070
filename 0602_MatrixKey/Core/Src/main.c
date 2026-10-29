/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 3x4 ??????,??? PF0~PF7 ?????
  * @note           ?? STM32F407ZGT6 ???(?? K1~K12?L1~L8)
  *
  *   ?:PE4 = K1~K4,PE5 = K5~K8,PE6 = K9~K12
  *   ?:PE0 = COL1,PE1 = COL2,PE2 = COL3,PE3 = COL4
  *   LED:PF0~PF7 = L1~L8(L1 ? bit0)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
} KeypadPin_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define KEYPAD_ROW_NUM    3U
#define KEYPAD_COL_NUM    4U
#define KEYPAD_NO_KEY     0U

/* LED ??:1 = ?????,0 = ??????
   ???? 8 ? LED ??,????????????,????? 0? */
#define LED_ACTIVE_LOW    1

#define LED_ALL_PINS      (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | \
                           GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* ??:PE4 / PE5 / PE6,?? K1~K4 / K5~K8 / K9~K12 */
static const KeypadPin_t s_row[KEYPAD_ROW_NUM] =
{
  {GPIOE, GPIO_PIN_4},
  {GPIOE, GPIO_PIN_5},
  {GPIOE, GPIO_PIN_6}
};

/* ??:PE0 / PE1 / PE2 / PE3 */
static const KeypadPin_t s_col[KEYPAD_COL_NUM] =
{
  {GPIOE, GPIO_PIN_0},
  {GPIOE, GPIO_PIN_1},
  {GPIOE, GPIO_PIN_2},
  {GPIOE, GPIO_PIN_3}
};

volatile uint8_t g_key = 0U;    /* ???:?????? 1~12 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 3 ??????? = ???? */
static void Rows_AllHigh(void)
{
  uint8_t i;

  for (i = 0U; i < KEYPAD_ROW_NUM; i++)
  {
    HAL_GPIO_WritePin(s_row[i].port, s_row[i].pin, GPIO_PIN_SET);
  }
}

/* ????:?? 1~12,???? 0 */
static uint8_t Keypad_ScanRaw(void)
{
  uint8_t  r;
  uint8_t  c;
  uint8_t  i;
  uint8_t  key = KEYPAD_NO_KEY;
  volatile uint32_t d;

  for (r = 0U; r < KEYPAD_ROW_NUM; r++)
  {
    /* ?????,????? */
    for (i = 0U; i < KEYPAD_ROW_NUM; i++)
    {
      HAL_GPIO_WritePin(s_row[i].port, s_row[i].pin,
                        (i == r) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }

    /* ???????,? us ?? */
    for (d = 0U; d < 200U; d++)
    {
      __NOP();
    }

    /* ??????,???????? */
    for (c = 0U; c < KEYPAD_COL_NUM; c++)
    {
      if (HAL_GPIO_ReadPin(s_col[c].port, s_col[c].pin) == GPIO_PIN_RESET)
      {
        key = (uint8_t)(r * KEYPAD_COL_NUM + c + 1U);
        break;
      }
    }

    if (key != KEYPAD_NO_KEY)
    {
      break;
    }
  }

  Rows_AllHigh();
  return key;
}

/* ??????:?????????,?????,????????? */
static uint8_t Keypad_Scan(void)
{
  static uint8_t s_last = 0U;
  uint8_t key = Keypad_ScanRaw();

  if (key == KEYPAD_NO_KEY)
  {
    s_last = 0U;                  /* ??,?????? */
    return KEYPAD_NO_KEY;
  }

  if (key == s_last)
  {
    return KEYPAD_NO_KEY;         /* ????,????? */
  }

  HAL_Delay(10);                  /* ?? */
  if (Keypad_ScanRaw() != key)
  {
    return KEYPAD_NO_KEY;
  }

  s_last = key;
  return key;
}

/* ? 8 ? value ??? PF0~PF7(L1~L8),??? LED ?? */
static void LED_Show(uint8_t value)
{
#if (LED_ACTIVE_LOW != 0)
  value = (uint8_t)(~value);      /* ?????:?? */
#endif
  GPIOF->ODR = (uint16_t)((GPIOF->ODR & 0xFF00U) | (uint16_t)value);
}

static void Keypad_Init(void)
{
  Rows_AllHigh();
  LED_Show(0U);                   /* ???? */
}

static void Key_OnPress(uint8_t key)
{
  g_key = key;                    /* ????? */
  LED_Show(key);                  /* K1 -> 0000 0001,K12 -> 0000 1100 */
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();

  /* USER CODE BEGIN 2 */
  Keypad_Init();
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    uint8_t key = Keypad_Scan();

    if (key != KEYPAD_NO_KEY)
    {
      Key_OnPress(key);
    }
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* HSE 8MHz -> PLL -> 168MHz */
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  /* ??????? */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_SET);

  /* PE4~PE6:??,???? */
  GPIO_InitStruct.Pin   = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* PE0~PE3:??,?? + ?? */
  GPIO_InitStruct.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* PF0~PF7:LED,???? */
  GPIO_InitStruct.Pin   = LED_ALL_PINS;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

#if (LED_ACTIVE_LOW != 0)
  GPIOF->ODR |= 0x00FFU;          /* ?????:?? = ?? */
#else
  GPIOF->ODR &= 0xFF00U;          /* ?????:?? = ?? */
#endif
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

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
