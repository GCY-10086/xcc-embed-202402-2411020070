/**
 ******************************************************************************
 * ??:USART1 ???? + DHT11 ????? + LCD ?? + ?????(? main.c ??)
 * ??:STM32F407ZET6   ???:??   ??:CMSIS-DAP / SWD
 * ???:ARM Compiler 6(Keil5,C99 ? C11)  ?:STM32F4 HAL
 *
 * ??:?????? tim.c / tim.h / usart.c / gpio.c / fsmc.c / stm32f4xx_it.c /
 *       main.h ??? CubeMX ????,?????;??????????
 *
 * ??(??? 11 ?):
 *   LCD   : FSMC NE4,16 ???,RS ? FSMC_A6,320x240 ??,?? IC = ILI9341
 *           ???? 0x6C00007E,???? 0x6C000080
 *   ???: FSMC NE3,16 ????,?????(???)??????(??,???)
 *   ??  : USART1 PA9=TX / PA10=RX,115200 8N1 ???
 *   DHT11 : DQ ? PC13,?? 4.7k ??? 3.3V;? EXTI13 ??? + DWT ???????
 *   ??  : PE0 / PE1 / PE2 ???“? / ? / ?”(????,????)
 *
 * ????:TIM6 1ms ???????;TIM7 1ms ?????????
 * ????:???? 7 ???????????(? ? ? ?? ? ? ?)
 *
 * ????(??):
 *   ???:ASCII ???,'\r\n' ??
 *     ENV,<??>,<??>,<??>,<????>   ??????(?? 0=??)
 *     ERR,<??>,<????>,<???>,<???> ??????/??/???
 *     ACK,OK\r\n                              ??????????
 *     ACK,FAIL\r\n                            ??????,????
 *   ???:7 ??????;????? 1 ?? 0xFF ???????
 *           ?? 0xFF ???????????,???????????
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- FSMC ?????? CPU ???(? 11 ???????) ---- */
#define SEG_ADDR        (0x68000000UL)   /* NE3:???,?????????????? */
#define LCD_CMD_ADDR    (0x6C00007EUL)   /* NE4,A6=0 ? RS=0,??? */
#define LCD_DAT_ADDR    (0x6C000080UL)   /* NE4,A6=1 ? RS=1,??? / ?? */

/* ??????? 16 ???????,volatile ???,????????????? */
#define PORT16(a)       (*(volatile uint16_t *)(a))

/* ---- ????(ILI9341,?? 320×240) ---- */
#define LCD_W           320U
#define LCD_H           240U

/* ---- RGB565 ?? ---- */
#define C_BLACK         0x0000U
#define C_WHITE         0xFFFFU
#define C_RED           0xF800U
#define C_GREEN         0x07E0U
#define C_BLUE          0x001FU

/* ---- ?? ---- */
#define FONT_W          8U               /* ????? 8 ?? */
#define FONT_H          16U              /* ????? 16 ?? */

/* ---- ??? ---- */
#define SEG_DIGITS      6U               /* ??:?? ?? ?? */
#define SEG_BLANK       10U              /* ????? 10 = ?? */

/* ---- ????????:128 ??,????????? ? ??? 127 ?? ---- */
#define RXQ_SIZE        128U

/* ---- 7 ?????? ---- */
#define PK_YEAR         0U               /* ?(??? 0~99) */
#define PK_MONTH        1U               /* ? 1~12 */
#define PK_DAY          2U               /* ? 1~???? */
#define PK_WEEK         3U               /* ?? 1~7(1=?? … 7=??) */
#define PK_HOUR         4U               /* ? 0~23 */
#define PK_MIN          5U               /* ? 0~59 */
#define PK_SEC          6U               /* ? 0~59 */
#define PK_LEN          7U               /* ?? 7 ?? */
#define PROBE_BYTE      0xFFU            /* ????????????? */

/* ---- DHT11 ????(??:?? / ??) ---- */
#define DHT_FIRST_MS    2100U            /* ??????????? 2.1 s */
#define DHT_PERIOD_MS   2100U            /* ????????? 2.1 s */
#define DHT_START_MS    20U              /* ???? 20 ms ?????? */
#define DHT_WAIT_MS     10U              /* ????? 10 ms(40 ?? 4 ms) */
#define DHT_RESP_LOW_US 60U              /* ?????? 80 µs,? 60 µs ??? */
#define DHT_BIT_US      50U              /* ??? >50 µs ? 1,<50 µs ? 0 */

/* ---- ?? ---- */
#define KEY_ADJUST_EN   1U               /* 1:?? PE0/PE1/PE2 ??;0:?? */
#define KEY_DEB_MS      20U              /* 20 ms ?? */

/* USER CODE END PD */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* ??“?? + ????”? LCD ????? */
typedef struct
{
    uint8_t cmd;                 /* ???? */
    uint8_t cnt;                 /* ?????????? */
    uint8_t dat[15];             /* ????,?? 15 ?(0xE0/0xE1 ?? 15 ?) */
} LcdInitItem;

/* ??????(???:??????????,?? RTC) */
typedef struct
{
    uint8_t year;                /* ?,???,? 26 ?? 2026 */
    uint8_t month;               /* ? 1~12 */
    uint8_t day;                 /* ? 1~31 */
    uint8_t week;                /* ?? 1~7,1=??,7=?? */
    uint8_t hour;                /* ? 0~23 */
    uint8_t min;                 /* ? 0~59 */
    uint8_t sec;                 /* ? 0~59 */
} ClockType;

/* USER CODE END PTD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* ???? tim.c / usart.c,?????,??????? */
extern TIM_HandleTypeDef  htim6;
extern TIM_HandleTypeDef  htim7;
extern UART_HandleTypeDef huart1;

/* ---- ????:???????????,?? volatile ---- */
volatile ClockType g_now = {26U, 9U, 1U, 2U, 0U, 0U, 0U};   /* ???????? */
volatile uint32_t  tick_ms     = 0U;      /* TIM6 ??? 1 ms ?? */
volatile uint8_t   sec_flag    = 0U;      /* ????? ? ??????? */
volatile uint8_t   date_fresh  = 0U;      /* ??????? ? ?????????? */
volatile uint8_t   day_changed = 0U;     /* ?????? ? ?????????? */
static   uint16_t  ms_in_sec   = 0U;      /* ??????(?? TIM6 ????) */

/* ---- ?????????(??????????????) ---- */
static volatile uint8_t  rxq[RXQ_SIZE];   /* ?????? */
static volatile uint16_t rxq_head = 0U;   /* ????? */
static volatile uint16_t rxq_tail = 0U;   /* ?????? */
static uint8_t  rx_byte  = 0U;            /* ??????? 1 ??? */
volatile uint32_t uart_bytes    = 0U;     /* ??????? */
volatile uint32_t uart_frames   = 0U;     /* ??????? */
volatile uint32_t uart_errors   = 0U;     /* ??? + ?????? */
volatile uint32_t uart_overflows = 0U;    /* ?????????? */
volatile uint32_t dht_sample    = 0U;     /* ????(???? +1,?? ENV/ERR) */
static uint8_t  packet[PK_LEN];           /* 7 ????? */
static uint8_t  pos = 0U;                 /* ????????? 0~6 */

/* ---- ???:TIM7 ??????? ---- */
static const uint8_t seg_tab[11] =        /* ????:0~9 + ?? */
{
    0xC0U, 0xF9U, 0xA4U, 0xB0U, 0x99U, 0x92U,
    0x82U, 0xF8U, 0x80U, 0x90U, 0xFFU
};
static const uint8_t sel_tab[SEG_DIGITS] = /* ??:???,???? */
{
    0xFEU, 0xFDU, 0xFBU, 0xF7U, 0xEFU, 0xDFU
};
volatile uint8_t seg_digits[SEG_DIGITS] = {0U, 0U, 0U, 0U, 0U, 0U};  /* ?????? 6 ? */
static uint8_t  seg_idx = 0U;             /* ???????? */

/* ---- DHT11 ---- */
static uint8_t  dht_state = 0U;           /* 0 ??;1 ?????;2 ?????? */
static uint32_t dht_t0    = 0U;           /* ?????? tick */
static uint32_t dht_next  = 0U;           /* ?????????? */
static uint32_t dht_rise_cyc = 0U;        /* ????????????? */
static volatile uint8_t dht_resp_seen = 0U; /* ?????????(80 µs) */
static volatile uint8_t dht_resp_done = 0U; /* ???????? */
static volatile uint8_t dht_bit_cnt  = 0U;  /* ???????? 0~40 */
static volatile uint8_t dht_done     = 0U;  /* 40 ??? */
static volatile uint8_t dht_raw[5]   = {0U, 0U, 0U, 0U, 0U};  /* ????/???????/????? */
static uint8_t  dht_humi_int = 0U, dht_humi_dec = 0U;          /* ?????? */
static uint8_t  dht_temp_int = 0U, dht_temp_dec = 0U;          /* ?????? */
static uint8_t  dht_temp_neg = 0U;         /* ???? 1=? */
volatile uint8_t dht_have_data = 0U;      /* ??????? */
volatile uint8_t dht_status = 0U;         /* 0 ??;1 ??;2 ????;3 ??? */
volatile uint8_t dht_new = 0U;            /* ???? ? ????? */
volatile uint32_t dht_succ = 0U, dht_fail = 0U;   /* ?? / ???? */

/* ---- ?????? ---- */
static uint8_t last_sec_drawn = 0xFFU;    /* ???????,???????? */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);           /* CubeMX ??,?????? */
void Error_Handler(void);                /* ????,tim.c ???? */
void MX_FSMC_Init(void);                 /* fsmc.c ???,????? */

/* USER CODE BEGIN PFP */
/* LCD ?? */
static void lcd_cmd(uint8_t c);
static void lcd_dat(uint16_t d);
static void lcd_init(void);
static void lcd_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
static void lcd_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
static void lcd_char(uint16_t x, uint16_t y, char ch, uint16_t size, uint16_t fg, uint16_t bg);
static void lcd_str(uint16_t x, uint16_t y, uint16_t size, uint16_t fg, uint16_t bg, const char *s);
static void lcd_str_center(uint16_t y, uint16_t size, uint16_t fg, uint16_t bg, const char *s);

/* ??? */
static void seg_scan_step(void);

/* ????? */
static uint8_t  is_leap(uint8_t yy);
static uint8_t  days_in_month(uint8_t yy, uint8_t mm);
static void     clock_inc_1s(void);
static uint8_t  packet_is_valid(const uint8_t *p);
static void     clock_apply(const uint8_t *p);

/* ?? */
static void rxq_push(uint8_t b);
static void uart_tx_str(const char *s);
static void append_u32(char *buf, uint16_t *pi, uint32_t v);
static void report_dht(void);
static void app_task(void);

/* DHT11 */
static void dwt_init(void);
static void dht_pin_low(void);
static void dht_pin_input(void);
static void dht_task(void);

/* ?? */
static void ui_static(void);
static void ui_time(void);
static void ui_date(void);
static void ui_dht(void);
static void ui_status(const char *s);
static void ui_task(void);

/* ?? */
static void key_task(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =============================================================================
 * ??LCD ??(FSMC ????,???? 11 ?? lcd.c,???????)
 * ===========================================================================*/

/* ?????:RS=0 */
static void lcd_cmd(uint8_t c)
{
    PORT16(LCD_CMD_ADDR) = (uint16_t)c;
}

/* ??????????:RS=1 */
static void lcd_dat(uint16_t d)
{
    PORT16(LCD_DAT_ADDR) = d;
}

/* ILI9341 ??????:??????????,?? 11 ??????? */
static const LcdInitItem init_tab[] =
{
    {0xCFU,  3U, {0x00U, 0xC1U, 0x30U}},
    {0xEDU,  4U, {0x64U, 0x03U, 0x12U, 0x81U}},
    {0xEBU,  3U, {0x85U, 0x10U, 0x7AU}},
    {0xCBU,  5U, {0x39U, 0x2CU, 0x00U, 0x34U, 0x02U}},
    {0xF7U,  1U, {0x20U}},
    {0xEAU,  2U, {0x00U, 0x00U}},
    {0xC0U,  1U, {0x1BU}},
    {0xC1U,  1U, {0x01U}},
    {0xC5U,  2U, {0x30U, 0x30U}},
    {0xC7U,  1U, {0xB7U}},
    {0x36U,  1U, {0x68U}},                    /* MX|MV|BGR:?? 320×240 */
    {0x3AU,  1U, {0x55U}},                    /* 16 ? RGB565 */
    {0xB1U,  2U, {0x00U, 0x1AU}},
    {0xB6U,  2U, {0x0AU, 0xA2U}},
    {0xF2U,  1U, {0x00U}},
    {0x26U,  1U, {0x01U}},
    {0xE0U, 15U, {0x0FU, 0x2AU, 0x28U, 0x08U, 0x0EU, 0x08U, 0x54U, 0xA9U,
                  0x43U, 0x0AU, 0x0FU, 0x00U, 0x00U, 0x00U, 0x00U}},
    {0xE1U, 15U, {0x00U, 0x15U, 0x17U, 0x07U, 0x11U, 0x06U, 0x2BU, 0x56U,
                  0x3CU, 0x05U, 0x10U, 0x0FU, 0x3FU, 0x3FU, 0x0FU}}
};

/* ?????:??? 150 ms,?????,?? Sleep Out ? 120 ms ??? */
static void lcd_init(void)
{
    uint8_t i;
    uint8_t j;
    uint8_t n;

    HAL_Delay(150U);                          /* ILI9341 ????????? */

    n = (uint8_t)(sizeof(init_tab) / sizeof(init_tab[0]));
    for (i = 0U; i < n; i++)                  /* ??????? */
    {
        lcd_cmd(init_tab[i].cmd);             /* ???? */
        for (j = 0U; j < init_tab[i].cnt; j++)/* ?????????? */
        {
            lcd_dat(init_tab[i].dat[j]);      /* ???????,???? */
        }
    }

    lcd_cmd(0x11U);                           /* Sleep Out */
    HAL_Delay(120U);                          /* ??????? */
    lcd_cmd(0x29U);                           /* Display On */
}

/* ??:0x2A ????,0x2B ????,0x2C ?????? data ?????? */
static void lcd_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    lcd_cmd(0x2AU);                                       /* Column Address Set */
    lcd_dat((uint16_t)(x0 >> 8));  lcd_dat((uint16_t)(x0 & 0xFFU));
    lcd_dat((uint16_t)(x1 >> 8));  lcd_dat((uint16_t)(x1 & 0xFFU));

    lcd_cmd(0x2BU);                                       /* Page Address Set */
    lcd_dat((uint16_t)(y0 >> 8));  lcd_dat((uint16_t)(y0 & 0xFFU));
    lcd_dat((uint16_t)(y1 >> 8));  lcd_dat((uint16_t)(y1 & 0xFFU));

    lcd_cmd(0x2CU);                                       /* Memory Write */
}

/* ????(??????):?????????? */
static void lcd_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint32_t total;                            /* ?????? 320*240=76800,?? 32 ? */
    uint32_t i;

    if (x1 >= LCD_W) { x1 = (uint16_t)(LCD_W - 1U); }     /* ??????,???? */
    if (y1 >= LCD_H) { y1 = (uint16_t)(LCD_H - 1U); }

    total = (uint32_t)(x1 - x0 + 1U) * (uint32_t)(y1 - y0 + 1U);
    lcd_window(x0, y0, x1, y1);                /* ?????? */
    for (i = 0U; i < total; i++)               /* ?????? */
    {
        lcd_dat(color);
    }
}

/* -----------------------------------------------------------------------------
 * 8×16 ASCII ??(0x20~0x7E ? 95 ???),??? 16 ???? 1 ??,bit7 ?????
 * ?????,??????;24/32 ????? 16 ?????????
 * ---------------------------------------------------------------------------*/
static const uint8_t font8x16[95][16] =
{
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x20 ' ' */
    {0x00, 0x00, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00},    /* 0x21 '!' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x24, 0x24, 0x24, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x22 '"' */
    {0x00, 0x00, 0x16, 0x14, 0x34, 0x7E, 0x24, 0x2C, 0x28, 0xFE, 0x68, 0x48, 0x58, 0x00, 0x00, 0x00},    /* 0x23 '#' */
    {0x00, 0x00, 0x18, 0x7C, 0x40, 0xD0, 0x70, 0x3C, 0x1E, 0x12, 0x02, 0x7E, 0x18, 0x00, 0x10, 0x00},    /* 0x24 '$' */
    {0x00, 0x00, 0x70, 0xD0, 0x98, 0xD0, 0x72, 0x0C, 0x30, 0x46, 0x09, 0x09, 0x09, 0x06, 0x00, 0x00},    /* 0x25 '%' */
    {0x00, 0x00, 0x38, 0x20, 0x60, 0x60, 0x20, 0x70, 0x52, 0xDA, 0xCE, 0xC6, 0x46, 0x3A, 0x00, 0x00},    /* 0x26 '&' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x27 '' */
    {0x00, 0x08, 0x18, 0x10, 0x30, 0x30, 0x20, 0x20, 0x20, 0x20, 0x30, 0x30, 0x10, 0x18, 0x08, 0x00},    /* 0x28 '(' */
    {0x00, 0x30, 0x10, 0x18, 0x18, 0x08, 0x0C, 0x0C, 0x0C, 0x0C, 0x08, 0x18, 0x18, 0x10, 0x30, 0x00},    /* 0x29 ')' */
    {0x00, 0x00, 0x00, 0x00, 0x08, 0x08, 0x4B, 0x3C, 0x3C, 0x4B, 0x08, 0x08, 0x00, 0x00, 0x00, 0x00},    /* 0x2A '*' */
    {0x00, 0x00, 0x00, 0x18, 0x18, 0x18, 0x18, 0x7F, 0x7F, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00},    /* 0x2B '+' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x18, 0x10, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x2C ',' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x2D '-' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x30, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x2E '.' */
    {0x00, 0x03, 0x02, 0x06, 0x06, 0x04, 0x0C, 0x08, 0x18, 0x18, 0x10, 0x30, 0x20, 0x60, 0x40, 0x00},    /* 0x2F '/' */
    {0x00, 0x00, 0x38, 0x64, 0xC6, 0xC6, 0xC2, 0xD2, 0xD2, 0xC2, 0xC6, 0xC6, 0x64, 0x38, 0x00, 0x00},    /* 0x30 '0' */
    {0x00, 0x00, 0x78, 0xD8, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0xFE, 0x00, 0x00},    /* 0x31 '1' */
    {0x00, 0x00, 0x7C, 0xC6, 0x83, 0x03, 0x03, 0x06, 0x0C, 0x1C, 0x38, 0x30, 0x60, 0xFF, 0x00, 0x00},    /* 0x32 '2' */
    {0x00, 0x00, 0x3C, 0x46, 0x03, 0x03, 0x06, 0x3C, 0x06, 0x03, 0x03, 0x03, 0x86, 0x7C, 0x00, 0x00},    /* 0x33 '3' */
    {0x00, 0x00, 0x0C, 0x0C, 0x1C, 0x14, 0x24, 0x24, 0x64, 0x44, 0x7F, 0x04, 0x04, 0x04, 0x00, 0x00},    /* 0x34 '4' */
    {0x00, 0x00, 0x7E, 0x40, 0x40, 0x40, 0x7C, 0x46, 0x03, 0x03, 0x03, 0x03, 0x86, 0x7C, 0x00, 0x00},    /* 0x35 '5' */
    {0x00, 0x00, 0x3C, 0x60, 0x40, 0xC0, 0xFC, 0xE6, 0xC6, 0xC2, 0xC2, 0xC6, 0x66, 0x3C, 0x00, 0x00},    /* 0x36 '6' */
    {0x00, 0x00, 0xFF, 0x03, 0x06, 0x06, 0x06, 0x0C, 0x0C, 0x18, 0x18, 0x18, 0x30, 0x30, 0x00, 0x00},    /* 0x37 '7' */
    {0x00, 0x00, 0x3C, 0x66, 0xC6, 0xC6, 0x64, 0x3C, 0x66, 0xC6, 0xC2, 0xC6, 0x66, 0x3C, 0x00, 0x00},    /* 0x38 '8' */
    {0x00, 0x00, 0x38, 0x44, 0xC6, 0xC6, 0xC6, 0xC6, 0x4E, 0x3E, 0x06, 0x06, 0x4C, 0x78, 0x00, 0x00},    /* 0x39 '9' */
    {0x00, 0x00, 0x00, 0x30, 0x30, 0x30, 0x00, 0x00, 0x00, 0x30, 0x30, 0x30, 0x00, 0x00, 0x00, 0x00},    /* 0x3A ':' */
    {0x00, 0x00, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00, 0x18, 0x18, 0x18, 0x10, 0x30, 0x00, 0x00, 0x00},    /* 0x3B ';' */
    {0x00, 0x00, 0x00, 0x00, 0x03, 0x0E, 0x38, 0x60, 0x60, 0x38, 0x0E, 0x03, 0x00, 0x00, 0x00, 0x00},    /* 0x3C '<' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x7F, 0x7F, 0x00, 0x00, 0x7F, 0x7F, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x3D '=' */
    {0x00, 0x00, 0x00, 0x00, 0x40, 0x70, 0x1C, 0x07, 0x07, 0x1C, 0x70, 0x40, 0x00, 0x00, 0x00, 0x00},    /* 0x3E '>' */
    {0x00, 0x00, 0x78, 0x8C, 0x06, 0x06, 0x0C, 0x18, 0x30, 0x30, 0x30, 0x00, 0x30, 0x30, 0x00, 0x00},    /* 0x3F '?' */
    {0x00, 0x1C, 0x22, 0x43, 0x4F, 0xDB, 0x91, 0x91, 0x91, 0x91, 0xDB, 0x4F, 0x60, 0x30, 0x1E, 0x00},    /* 0x40 '@' */
    {0x00, 0x00, 0x18, 0x18, 0x1C, 0x3C, 0x24, 0x24, 0x26, 0x66, 0x7E, 0x42, 0x43, 0xC3, 0x00, 0x00},    /* 0x41 'A' */
    {0x00, 0x00, 0xFC, 0xC6, 0xC6, 0xC6, 0xC6, 0xFC, 0xC6, 0xC2, 0xC3, 0xC2, 0xC6, 0xFC, 0x00, 0x00},    /* 0x42 'B' */
    {0x00, 0x00, 0x1E, 0x33, 0x60, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0x60, 0x33, 0x1E, 0x00, 0x00},    /* 0x43 'C' */
    {0x00, 0x00, 0xF8, 0xCC, 0xC6, 0xC6, 0xC2, 0xC2, 0xC2, 0xC2, 0xC6, 0xC6, 0xCC, 0xF8, 0x00, 0x00},    /* 0x44 'D' */
    {0x00, 0x00, 0x7E, 0xC0, 0xC0, 0xC0, 0xC0, 0x7E, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0x7E, 0x00, 0x00},    /* 0x45 'E' */
    {0x00, 0x00, 0x7E, 0x40, 0x40, 0x40, 0x40, 0x7E, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00},    /* 0x46 'F' */
    {0x00, 0x00, 0x1C, 0x22, 0x60, 0x40, 0x40, 0x40, 0x46, 0x42, 0x42, 0x62, 0x22, 0x1E, 0x00, 0x00},    /* 0x47 'G' */
    {0x00, 0x00, 0xC2, 0xC2, 0xC2, 0xC2, 0xC2, 0xFE, 0xC2, 0xC2, 0xC2, 0xC2, 0xC2, 0xC2, 0x00, 0x00},    /* 0x48 'H' */
    {0x00, 0x00, 0x7F, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7F, 0x00, 0x00},    /* 0x49 'I' */
    {0x00, 0x00, 0x1F, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x66, 0x3C, 0x00, 0x00},    /* 0x4A 'J' */
    {0x00, 0x00, 0xC6, 0xCC, 0xC8, 0xD8, 0xF0, 0xF0, 0xF0, 0xD8, 0xC8, 0xCC, 0xC6, 0xC6, 0x00, 0x00},    /* 0x4B 'K' */
    {0x00, 0x00, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x7F, 0x00, 0x00},    /* 0x4C 'L' */
    {0x00, 0x00, 0x63, 0x67, 0xE7, 0xE7, 0xFF, 0xDB, 0xDB, 0xDB, 0xC3, 0xC3, 0xC3, 0xC3, 0x00, 0x00},    /* 0x4D 'M' */
    {0x00, 0x00, 0xC2, 0xE2, 0xE2, 0xF2, 0xF2, 0xD2, 0xDA, 0xDA, 0xCE, 0xCE, 0xC6, 0xC6, 0x00, 0x00},    /* 0x4E 'N' */
    {0x00, 0x00, 0x3C, 0x26, 0x62, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x62, 0x26, 0x3C, 0x00, 0x00},    /* 0x4F 'O' */
    {0x00, 0x00, 0x7C, 0xC6, 0xC2, 0xC3, 0xC2, 0xC6, 0x7C, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0x00, 0x00},    /* 0x50 'P' */
    {0x00, 0x3C, 0x26, 0x62, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x62, 0x26, 0x3C, 0x04, 0x06, 0x00},    /* 0x51 'Q' */
    {0x00, 0x00, 0xF8, 0xCC, 0xC4, 0xC4, 0xC4, 0xCC, 0xF8, 0xC8, 0xCC, 0xC4, 0xC6, 0xC2, 0x00, 0x00},    /* 0x52 'R' */
    {0x00, 0x00, 0x3C, 0x66, 0xC0, 0xC0, 0xC0, 0x78, 0x1C, 0x06, 0x02, 0x02, 0xC6, 0x7C, 0x00, 0x00},    /* 0x53 'S' */
    {0x00, 0x00, 0xFF, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00},    /* 0x54 'T' */
    {0x00, 0x00, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0x67, 0x3C, 0x00, 0x00},    /* 0x55 'U' */
    {0x00, 0x00, 0xC3, 0x43, 0x42, 0x62, 0x66, 0x26, 0x24, 0x24, 0x3C, 0x1C, 0x18, 0x18, 0x00, 0x00},    /* 0x56 'V' */
    {0x00, 0x00, 0x82, 0x82, 0xC2, 0xD2, 0xDA, 0xDA, 0x7E, 0x6E, 0x6E, 0x6C, 0x64, 0x64, 0x00, 0x00},    /* 0x57 'W' */
    {0x00, 0x00, 0x42, 0x66, 0x24, 0x2C, 0x18, 0x18, 0x18, 0x38, 0x2C, 0x64, 0x46, 0xC2, 0x00, 0x00},    /* 0x58 'X' */
    {0x00, 0x00, 0xC3, 0x42, 0x66, 0x24, 0x3C, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00},    /* 0x59 'Y' */
    {0x00, 0x00, 0xFF, 0x06, 0x06, 0x0C, 0x0C, 0x18, 0x18, 0x30, 0x20, 0x60, 0xC0, 0xFF, 0x00, 0x00},    /* 0x5A 'Z' */
    {0x00, 0x38, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x38, 0x00},    /* 0x5B '[' */
    {0x00, 0x40, 0x60, 0x20, 0x30, 0x10, 0x18, 0x18, 0x08, 0x0C, 0x04, 0x06, 0x06, 0x02, 0x03, 0x00},    /* 0x5C '\' */
    {0x00, 0x38, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x38, 0x00},    /* 0x5D ']' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x3C, 0x24, 0x66, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x5E '^' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x5F '_' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x10, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x60 '`' */
    {0x00, 0x00, 0x00, 0x3C, 0x42, 0x03, 0x3F, 0xE3, 0xC3, 0xC3, 0xC7, 0x7B, 0x00, 0x00, 0x00, 0x00},    /* 0x61 'a' */
    {0x00, 0xC0, 0xC0, 0xC0, 0xC0, 0xFC, 0xE6, 0xC6, 0xC2, 0xC2, 0xC2, 0xC6, 0xE6, 0xFC, 0x00, 0x00},    /* 0x62 'b' */
    {0x00, 0x00, 0x00, 0x1E, 0x31, 0x60, 0x40, 0x40, 0x40, 0x60, 0x31, 0x1E, 0x00, 0x00, 0x00, 0x00},    /* 0x63 'c' */
    {0x00, 0x03, 0x03, 0x03, 0x03, 0x3F, 0x67, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0x67, 0x3F, 0x00, 0x00},    /* 0x64 'd' */
    {0x00, 0x00, 0x00, 0x3C, 0x66, 0xC2, 0xC2, 0xFE, 0xC0, 0xC0, 0x62, 0x3C, 0x00, 0x00, 0x00, 0x00},    /* 0x65 'e' */
    {0x00, 0x0F, 0x18, 0x18, 0x18, 0x7F, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00},    /* 0x66 'f' */
    {0x00, 0x3B, 0x67, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0x67, 0x3B, 0x03, 0x02, 0x46, 0x3C, 0x00, 0x00},    /* 0x67 'g' */
    {0x00, 0x40, 0x40, 0x40, 0x40, 0x5E, 0x66, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x00, 0x00},    /* 0x68 'h' */
    {0x00, 0x18, 0x18, 0x00, 0x00, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0xFE, 0x00, 0x00},    /* 0x69 'i' */
    {0x00, 0x0C, 0x0C, 0x00, 0x3C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x08, 0x78, 0x00},    /* 0x6A 'j' */
    {0x00, 0x40, 0x40, 0x40, 0x40, 0x46, 0x4C, 0x58, 0x70, 0x78, 0x4C, 0x44, 0x46, 0x43, 0x00, 0x00},    /* 0x6B 'k' */
    {0x00, 0xF0, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x18, 0x0F, 0x00, 0x00},    /* 0x6C 'l' */
    {0x00, 0x00, 0x00, 0x76, 0x5A, 0x5B, 0x5B, 0x5B, 0x5B, 0x5B, 0x5B, 0x5B, 0x00, 0x00, 0x00, 0x00},    /* 0x6D 'm' */
    {0x00, 0x00, 0x00, 0x5E, 0x66, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x00, 0x00, 0x00, 0x00},    /* 0x6E 'n' */
    {0x00, 0x00, 0x00, 0x3C, 0x66, 0xC6, 0xC2, 0xC2, 0xC2, 0xC6, 0x66, 0x3C, 0x00, 0x00, 0x00, 0x00},    /* 0x6F 'o' */
    {0x00, 0xFC, 0xE6, 0xC6, 0xC2, 0xC2, 0xC2, 0xC6, 0xE6, 0xFC, 0xC0, 0xC0, 0xC0, 0xC0, 0x00, 0x00},    /* 0x70 'p' */
    {0x00, 0x3F, 0x67, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0x67, 0x3F, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00},    /* 0x71 'q' */
    {0x00, 0x00, 0x00, 0xDC, 0xE6, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0x00, 0x00, 0x00, 0x00},    /* 0x72 'r' */
    {0x00, 0x00, 0x00, 0x3C, 0x62, 0x40, 0x60, 0x3E, 0x06, 0x03, 0x46, 0x3C, 0x00, 0x00, 0x00, 0x00},    /* 0x73 's' */
    {0x00, 0x00, 0x30, 0x30, 0x30, 0xFF, 0x30, 0x30, 0x30, 0x30, 0x30, 0x10, 0x18, 0x1F, 0x00, 0x00},    /* 0x74 't' */
    {0x00, 0x00, 0x00, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x43, 0x67, 0x3B, 0x00, 0x00, 0x00, 0x00},    /* 0x75 'u' */
    {0x00, 0x00, 0x00, 0x42, 0x42, 0x66, 0x26, 0x24, 0x34, 0x3C, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00},    /* 0x76 'v' */
    {0x00, 0x00, 0x00, 0x82, 0x82, 0xC2, 0xD2, 0x52, 0x7E, 0x6C, 0x6C, 0x64, 0x00, 0x00, 0x00, 0x00},    /* 0x77 'w' */
    {0x00, 0x00, 0x00, 0x62, 0x26, 0x3C, 0x18, 0x18, 0x1C, 0x24, 0x66, 0x42, 0x00, 0x00, 0x00, 0x00},    /* 0x78 'x' */
    {0x00, 0x43, 0x62, 0x66, 0x26, 0x24, 0x34, 0x1C, 0x1C, 0x18, 0x18, 0x18, 0x10, 0x60, 0x00, 0x00},    /* 0x79 'y' */
    {0x00, 0x00, 0x00, 0x7F, 0x03, 0x06, 0x0C, 0x18, 0x30, 0x30, 0x60, 0x7F, 0x00, 0x00, 0x00, 0x00},    /* 0x7A 'z' */
    {0x00, 0x0C, 0x18, 0x10, 0x10, 0x10, 0x10, 0x70, 0x30, 0x10, 0x10, 0x10, 0x10, 0x18, 0x0C, 0x00},    /* 0x7B '{' */
    {0x00, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00},    /* 0x7C '|' */
    {0x00, 0x70, 0x10, 0x10, 0x10, 0x10, 0x18, 0x0C, 0x18, 0x10, 0x10, 0x10, 0x10, 0x30, 0x70, 0x00},    /* 0x7D '}' */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x71, 0x7F, 0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},    /* 0x7E '~' */
};
/* ?????:size ???????(16/24/32),????? size/2;
   fg ????,bg ???,???“?????”??,???? 11 ?????? */
static void lcd_char(uint16_t x, uint16_t y, char ch, uint16_t size, uint16_t fg, uint16_t bg)
{
    uint8_t  idx;                              /* ???? 0~94 */
    uint16_t w;                                /* ????? = size/2 */
    uint16_t h;                                /* ????? = size */
    uint16_t dx, dy;                           /* ?????? */
    uint16_t sx, sy;                           /* ??? 8×16 ??????? */

    if ((ch < ' ') || (ch > '~'))              /* ???????????,??? */
    {
        ch = ' ';
    }
    idx = (uint8_t)(ch - ' ');                 /* ??? 0x20 ??,??? 32 */

    h = size;                                  /* ??? */
    w = (uint16_t)(size / 2U);                  /* ???,?? 1:2 ????? */

    lcd_window(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U));   /* ???????? */

    for (dy = 0U; dy < h; dy++)                /* ?????? */
    {
        sy = (uint16_t)(((uint32_t)dy * FONT_H) / h);   /* ??????,??????? */
        for (dx = 0U; dx < w; dx++)            /* ?????? */
        {
            sx = (uint16_t)(((uint32_t)dx * FONT_W) / w);   /* ?????? */
            if ((font8x16[idx][sy] & (uint8_t)(0x80U >> sx)) != 0U)
            {
                lcd_dat(fg);                   /* ??? 1 ? ??? */
            }
            else
            {
                lcd_dat(bg);                   /* ??? 0 ? ?? */
            }
        }
    }
}

/* ??????(??? string.h,?????) */
static uint16_t slen(const char *s)
{
    uint16_t n = 0U;
    while (*s != '\0')
    {
        n++;
        s++;
    }
    return n;
}

/* ?????????,?? (x,y),?? size */
static void lcd_str(uint16_t x, uint16_t y, uint16_t size, uint16_t fg, uint16_t bg, const char *s)
{
    uint16_t cx = x;                           /* ???????? x */
    while (*s != '\0')
    {
        lcd_char(cx, y, *s, size, fg, bg);     /* ????? */
        cx = (uint16_t)(cx + size / 2U);        /* ??? = size/2,????? */
        s++;                                   /* ????? */
    }
}

/* ???????:?“??? - ????”????,?? 320 ??????? */
static void lcd_str_center(uint16_t y, uint16_t size, uint16_t fg, uint16_t bg, const char *s)
{
    uint16_t len = slen(s);
    uint16_t w   = (uint16_t)(len * (size / 2U));
    uint16_t x   = (uint16_t)((LCD_W - w) / 2U);   /* ???? */
    lcd_str(x, y, size, fg, bg, s);
}

/* =============================================================================
 * ?????(FSMC NE3,???????? + ??;? TIM7 1 ms ??????)
 * ===========================================================================*/

/* ???:??????????,??“?? + ??”?? NE3,??????? */
static void seg_scan_step(void)
{
    uint8_t  d;                                /* ?????? 0~9 ? 10(??) */
    uint8_t  code;                             /* ?? */

    d = seg_digits[seg_idx];                   /* ?????? */
    if (d > SEG_BLANK)
    {
        d = SEG_BLANK;                         /* ???????,???? */
    }
    code = seg_tab[d];                         /* ?????? */

    if ((seg_idx == 1U) || (seg_idx == 3U))    /* ? 2 ??? 4 ???????? */
    {
        code = (uint8_t)(code & (uint8_t)(~0x80U));   /* dp ? bit7,? 0 ??? */
    }

    PORT16(SEG_ADDR) = (uint16_t)(((uint16_t)sel_tab[seg_idx] << 8) | (uint16_t)code);
    /* ??? = ??(???),??? = ??(??,???),?? 74HC573 ???? */

    seg_idx++;                                 /* ????? */
    if (seg_idx >= SEG_DIGITS)
    {
        seg_idx = 0U;                          /* ????????,1 ms ?? ? ??? 6 ms ?? */
    }
}

/* =============================================================================
 * ??????:????????? 1 ??????????
 * ===========================================================================*/

/* ????:?? 4 ?????? 100 ??,??? 400 ??(????? 2000+yy) */
static uint8_t is_leap(uint8_t yy)
{
    uint16_t y = (uint16_t)(2000U + (uint16_t)yy);   /* ???????,?????? */
    if (((y % 4U) == 0U) && ((y % 100U) != 0U))
    {
        return 1U;
    }
    if ((y % 400U) == 0U)
    {
        return 1U;
    }
    return 0U;
}

/* ?????????;??????? month ?? 1~12 ??,??????? */
static uint8_t days_in_month(uint8_t yy, uint8_t mm)
{
    static const uint8_t dim[12] =
    {
        31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
    };

    if (mm == 2U)                              /* ?????? */
    {
        return (uint8_t)(is_leap(yy) ? 29U : 28U);
    }
    return dim[mm - 1U];                        /* ????,mm-1 ??? */
}

/* ?? 1 ?????:???????????;????????? */
static void clock_inc_1s(void)
{
    g_now.sec++;                               /* ? +1 */
    if (g_now.sec < 60U)
    {
        return;                                /* ?? 1 ??,??????? */
    }
    g_now.sec = 0U;                            /* ?? 0 */
    g_now.min++;                               /* ? +1 */
    if (g_now.min < 60U)
    {
        return;
    }
    g_now.min = 0U;                            /* ?? 0 */
    g_now.hour++;                              /* ? +1 */
    if (g_now.hour < 24U)
    {
        return;
    }
    g_now.hour = 0U;                           /* ?? 24 ? ???? */

    g_now.day++;                               /* ? +1,?????????? */
    if (g_now.day > days_in_month(g_now.year, g_now.month))
    {
        g_now.day = 1U;                        /* ???????? ? ??? */
        g_now.month++;
        if (g_now.month > 12U)
        {
            g_now.month = 1U;                  /* 12 ??? ? ??? */
            g_now.year++;
            if (g_now.year >= 100U)            /* ?????????,2099 ?? 2000 */
            {
                g_now.year = 0U;
            }
        }
    }

    /* ???“???????”:1=?? … 7=??,7 ??? 1 */
    g_now.week = (uint8_t)(g_now.week % 7U + 1U);

    day_changed = 1U;                         /* ???????????? */
}

/* ???? 7 ??????:?????????? 1,?????? 0 */
static uint8_t packet_is_valid(const uint8_t *p)
{
    if (p[PK_YEAR] > 99U)                      /* ????? 0~99 */
    {
        return 0U;
    }
    if ((p[PK_MONTH] < 1U) || (p[PK_MONTH] > 12U))   /* ? 1~12 */
    {
        return 0U;
    }
    /* ?????????????,??????,?? dim[mm-1] ?? */
    if ((p[PK_DAY] < 1U) || (p[PK_DAY] > days_in_month(p[PK_YEAR], p[PK_MONTH])))
    {
        return 0U;
    }
    if ((p[PK_WEEK] < 1U) || (p[PK_WEEK] > 7U))      /* ?? 1~7 */
    {
        return 0U;
    }
    if (p[PK_HOUR] > 23U)                      /* ? 0~23 */
    {
        return 0U;
    }
    if (p[PK_MIN] > 59U)                       /* ? 0~59 */
    {
        return 0U;
    }
    if (p[PK_SEC] > 59U)                       /* ? 0~59 */
    {
        return 0U;
    }
    return 1U;                                 /* ???????? */
}

/* ???????????;??????? TIM6,?? 7 ???????? 1 ms ???? */
static void clock_apply(const uint8_t *p)
{
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);        /* ?? TIM6 ??(???????) */
    g_now.year  = p[PK_YEAR];
    g_now.month = p[PK_MONTH];
    g_now.day   = p[PK_DAY];
    g_now.week  = p[PK_WEEK];
    g_now.hour  = p[PK_HOUR];
    g_now.min   = p[PK_MIN];
    g_now.sec   = p[PK_SEC];
    ms_in_sec   = 0U;                          /* ???????,????????? 1 ? */
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);         /* ?? TIM6 ?? */

    date_fresh = 1U;                           /* ???????????? */
}

/* =============================================================================
 * ????:?????,?????????????? ASCII ???
 * ===========================================================================*/

/* ?????:? 1 ?????????,??????????? */
static void rxq_push(uint8_t b)
{
    uint16_t next = (uint16_t)((rxq_head + 1U) % RXQ_SIZE);   /* ?????? */

    if (next == rxq_tail)                     /* ??????????? ? ??? */
    {
        uart_overflows++;                      /* ?????,?????? */
        return;                                /* ????? */
    }
    rxq[rxq_head] = b;                         /* ???? */
    rxq_head = next;                           /* ?????,??????? */
}

/* ???????;??????????????,??????????? */
static void uart_tx_str(const char *s)
{
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)slen(s), 50U);
}

/* ?????????????(?????),???????? *pi */
static void append_u32(char *buf, uint16_t *pi, uint32_t v)
{
    char tmp[10];
    uint8_t k = 0U;
    uint16_t i = *pi;

    if (v == 0U)
    {
        buf[i++] = '0';
    }
    else
    {
        while ((v != 0U) && (k < 10U))
        {
            tmp[k++] = (char)('0' + (uint8_t)(v % 10U));
            v /= 10U;
        }
        while (k != 0U)
        {
            k--;
            buf[i++] = tmp[k];
        }
    }
    *pi = i;
}

/* ?????????:??? ENV ?,??? ERR ?;?????????? */
static void report_dht(void)
{
    char buf[48];
    uint16_t i = 0U;

    dht_sample++;                              /* ????,???? +1 */

    if ((dht_status == 0U) && (dht_have_data != 0U))
    {
        buf[i++] = 'E'; buf[i++] = 'N'; buf[i++] = 'V'; buf[i++] = ',';
        if (dht_temp_neg != 0U)
        {
            buf[i++] = '-';                    /* ?????? */
        }
        buf[i++] = (char)('0' + (dht_temp_int / 10U));
        buf[i++] = (char)('0' + (dht_temp_int % 10U));
        buf[i++] = '.';
        buf[i++] = (char)('0' + (dht_temp_dec % 10U));
        buf[i++] = ',';
        buf[i++] = (char)('0' + (dht_humi_int / 10U));
        buf[i++] = (char)('0' + (dht_humi_int % 10U));
        buf[i++] = '.';
        buf[i++] = (char)('0' + (dht_humi_dec % 10U));
        buf[i++] = ',';
        buf[i++] = '0';                        /* ?? 0 = ?? */
        buf[i++] = ',';
        append_u32(buf, &i, dht_sample);
    }
    else
    {
        buf[i++] = 'E'; buf[i++] = 'R'; buf[i++] = 'R'; buf[i++] = ',';
        buf[i++] = (char)('0' + dht_status);  /* 1 ?? / 2 ???? / 3 ??? */
        buf[i++] = ',';
        append_u32(buf, &i, dht_sample);
        buf[i++] = ',';
        append_u32(buf, &i, dht_succ);
        buf[i++] = ',';
        append_u32(buf, &i, dht_fail);
    }
    buf[i++] = '\r';
    buf[i++] = '\n';
    buf[i] = '\0';

    uart_tx_str(buf);
}

/* ?????:?????????——0xFF ????????? 7 ?????? ACK */
static void app_task(void)
{
    uint8_t b;                                 /* ??????? */

    if (rxq_head == rxq_tail)                  /* ???,????,??? */
    {
        return;
    }

    b = rxq[rxq_tail];                         /* ?????? */
    rxq_tail = (uint16_t)((rxq_tail + 1U) % RXQ_SIZE);   /* ????? */
    uart_bytes++;                              /* ??????? +1 */

    if (b == PROBE_BYTE)                       /* ????:???????? */
    {
        pos = 0U;
        return;
    }

    packet[pos] = b;                           /* ?? 7 ????? */
    pos++;                                     /* ???? +1 */

    if (pos >= PK_LEN)                         /* ?? 7 ???,???? */
    {
        pos = 0U;                              /* ????,????? */
        if (packet_is_valid(packet))           /* ????????? */
        {
            clock_apply(packet);
            uart_frames++;                     /* ????? +1 */
            uart_tx_str("ACK,OK\r\n");          /* ASCII ??:????? */
        }
        else
        {
            uart_errors++;                     /* ???:???? */
            uart_tx_str("ACK,FAIL\r\n");        /* ASCII ??:??? */
        }
    }
}

/* =============================================================================
 * ??DHT11(PC13):???? 20 ms ? ?? ? ????? + DWT ??? ? ? 40 ?
 * ===========================================================================*/

#define DHT_PORT   GPIOC                        /* DQ ? GPIOC */
#define DHT_PIN    GPIO_PIN_13                  /* ? 13 ?,?? 4.7k ?? */

static uint32_t us_div = 168U;                 /* 1 µs ????? HCLK ??,??????? */
static uint32_t dht_fall_cyc = 0U;             /* ??????????? */

/* ?? DWT ?????:Cortex-M4 ??????,??? µs ???(?? RTC) */
static void dwt_init(void)
{
    us_div = SystemCoreClock / 1000000U;       /* 168 MHz ? 168 ??? = 1 µs */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* ?????? */
    DWT->CYCCNT = 0U;                          /* ???? */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;       /* ?????? */
}

/* ???????(????),? PC13 ???????? */
static void dht_pin_low(void)
{
    GPIO_InitTypeDef gi = {0};

    gi.Pin   = DHT_PIN;
    gi.Mode  = GPIO_MODE_OUTPUT_PP;            /* ????,??????? */
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT_PORT, &gi);              /* ???????,?????? */
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);   /* ?? 0 */
}

/* ????:???????????,????????? */
static void dht_pin_input(void)
{
    GPIO_InitTypeDef gi = {0};

    gi.Pin   = DHT_PIN;
    gi.Mode  = GPIO_MODE_IT_RISING_FALLING;    /* ?????????? EXTI ?? */
    gi.Pull  = GPIO_NOPULL;                    /* ???? 4.7k ???? */
    gi.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT_PORT, &gi);

    __HAL_GPIO_EXTI_CLEAR_IT(DHT_PIN);         /* ???????????????? */

    dht_rise_cyc = DWT->CYCCNT;                /* ????????????? */
    dht_fall_cyc = DWT->CYCCNT;
}

/* ???????? 0 ?? 1:? 40 ?? MSB ??????? raw[0..4] */
static void dht_bit_in(uint8_t bit)
{
    uint8_t byte_i = (uint8_t)(dht_bit_cnt / 8U);      /* ????? 0~4 */
    uint8_t bit_i  = (uint8_t)(7U - (dht_bit_cnt % 8U)); /* ??????,????? */

    if (bit != 0U)
    {
        dht_raw[byte_i] = (uint8_t)(dht_raw[byte_i] | (uint8_t)(1U << bit_i));
    }
    dht_bit_cnt++;                             /* ???? +1 */
    if (dht_bit_cnt >= 40U)                    /* 40 ??? */
    {
        dht_done = 1U;                         /* ???????? */
    }
}

/* ?????:??“?? ? ?? ? ?? ? ???”???? */
static void dht_task(void)
{
    uint32_t now = HAL_GetTick();              /* ?????,?????,?????? */
    uint8_t  i;

    switch (dht_state)
    {
        case 0U:                               /* ??,?????? */
            if (now >= dht_next)
            {
                dht_pin_low();                 /* ????,?????? */
                dht_t0    = now;
                dht_state = 1U;
            }
            break;

        case 1U:                               /* ????,???? 20 ms */
            if ((now - dht_t0) >= DHT_START_MS)
            {
                for (i = 0U; i < 5U; i++)      /* ????????? */
                {
                    dht_raw[i] = 0U;
                }
                dht_bit_cnt   = 0U;
                dht_resp_seen = 0U;             /* ???? 80 µs ????? */
                dht_resp_done = 0U;             /* ????????? */
                dht_done      = 0U;
                dht_pin_input();               /* ????,???? */
                dht_t0    = now;
                dht_state = 2U;
            }
            break;

        case 2U:                               /* ? 40 ???,??? */
            if (dht_done != 0U)
            {
                uint8_t sum = (uint8_t)(dht_raw[0] + dht_raw[1] + dht_raw[2] + dht_raw[3]);
                if (sum != dht_raw[4])         /* ????? ? ?????? */
                {
                    dht_status = 3U;           /* ?? 3:???? */
                    dht_fail++;
                }
                else                           /* ????????????? */
                {
                    dht_humi_int = dht_raw[0];
                    dht_humi_dec = dht_raw[1];
                    dht_temp_int = dht_raw[2];
                    dht_temp_dec = (uint8_t)(dht_raw[3] & 0x7FU);  /* ???? bit7 ??? */
                    dht_temp_neg = (uint8_t)((dht_raw[3] & 0x80U) != 0U);
                    dht_have_data = 1U;        /* ??????? */
                    dht_status    = 0U;        /* ?? */
                    dht_succ++;
                }
                dht_new   = 1U;                /* ????????????? */
                dht_state = 0U;
                dht_next  = now + DHT_PERIOD_MS; /* ?????? 2.1 s */
            }
            else if ((now - dht_t0) >= DHT_WAIT_MS)   /* 10 ms ???? ? ?? */
            {
                dht_status = 1U;               /* ?? 1:??????? */
                dht_fail++;
                dht_new   = 1U;
                dht_state = 0U;
                dht_next  = now + DHT_PERIOD_MS;
            }
            else
            {
                /* ?????,?????,???? */
            }
            break;

        default:
            dht_state = 0U;                    /* ?????????? */
            break;
    }
}

/* =============================================================================
 * ????:?? / ?? / ???? / ??? / DHT11 ??
 * ===========================================================================*/

static const char *week_name[8] =
{
    "?", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"
};

/* ?????????:?? + ????? + ??,????????? */
static void ui_static(void)
{
    lcd_fill(0U, 0U, (uint16_t)(LCD_W - 1U), 119U, C_WHITE);      /* ????? */
    lcd_fill(0U, 120U, (uint16_t)(LCD_W - 1U), (uint16_t)(LCD_H - 1U), C_BLUE);  /* ????? */
    lcd_str_center(24U, 16U, C_BLUE, C_WHITE, "USART Clock + DHT11 Monitor");    /* ??,???? */
}

/* ????:??????,?? 32 ??????,??????? */
static void ui_time(void)
{
    char s[10];

    s[0] = (char)('0' + (g_now.hour / 10U));      /* ???? */
    s[1] = (char)('0' + (g_now.hour % 10U));      /* ???? */
    s[2] = ':';                                   /* ??? */
    s[3] = (char)('0' + (g_now.min / 10U));       /* ???? */
    s[4] = (char)('0' + (g_now.min % 10U));       /* ???? */
    s[5] = ':';
    s[6] = (char)('0' + (g_now.sec / 10U));       /* ???? */
    s[7] = (char)('0' + (g_now.sec % 10U));       /* ???? */
    s[8] = '\0';                                  /* ????? */

    lcd_fill(80U, 64U, 207U, 95U, C_GREEN);       /* ?????(8 ? × 16 ?? = 128 ?) */
    lcd_str(80U, 64U, 32U, C_RED, C_GREEN, s);    /* ????,? 32 ?? */
}

/* ???????:????? 100~115 ???,????,????????????? */
static void ui_date(void)
{
    char s[32];
    uint16_t i = 0U;

    s[i++] = '2';                                 /* ????? 2 */
    s[i++] = '0';                                 /* ????? 0,??? 2000+yy */
    s[i++] = (char)('0' + (g_now.year / 10U));    /* ???? */
    s[i++] = (char)('0' + (g_now.year % 10U));    /* ???? */
    s[i++] = '-';                                 /* ????? */
    s[i++] = (char)('0' + (g_now.month / 10U));   /* ??? */
    s[i++] = (char)('0' + (g_now.month % 10U));   /* ??? */
    s[i++] = '-';
    s[i++] = (char)('0' + (g_now.day / 10U));     /* ??? */
    s[i++] = (char)('0' + (g_now.day % 10U));     /* ??? */
    s[i++] = ' ';                                 /* ??????? */
    s[i++] = ' ';

    if ((g_now.week >= 1U) && (g_now.week <= 7U)) /* ??? 1~7 ?????,???? */
    {
        const char *w = week_name[g_now.week];
        while (*w != '\0')
        {
            s[i] = *w;
            i++;
            w++;
        }
    }
    s[i] = '\0';                                  /* ?? */

    lcd_fill(0U, 100U, (uint16_t)(LCD_W - 1U), 115U, C_WHITE);   /* ????,??????? */
    lcd_str_center(100U, 16U, C_BLUE, C_WHITE, s);               /* ??,???? */
}

/* ?????:???????????,?????? */
static void ui_dht(void)
{
    char s[20];

    s[0] = 'T'; s[1] = 'e'; s[2] = 'm'; s[3] = 'p'; s[4] = ':'; s[5] = ' ';
    if (dht_have_data != 0U)                       /* ???????????? */
    {
        s[6] = (dht_temp_neg != 0U) ? '-' : ' ';   /* ?????? */
        s[7] = (char)('0' + (dht_temp_int / 10U));
        s[8] = (char)('0' + (dht_temp_int % 10U));
        s[9] = '.';
        s[10] = (char)('0' + (dht_temp_dec % 10U));
        s[11] = ' ';
        s[12] = 'C';
        s[13] = '\0';
    }
    else                                           /* ?????,???? */
    {
        s[6] = ' '; s[7] = '-'; s[8] = '-'; s[9] = '.'; s[10] = '-';
        s[11] = ' '; s[12] = 'C'; s[13] = '\0';
    }

    lcd_fill(0U, 120U, (uint16_t)(LCD_W - 1U), 143U, C_BLUE);   /* ????????? */
    lcd_str(16U, 120U, 24U, C_WHITE, C_BLUE, s);               /* ????,24 ?? */

    s[0] = 'H'; s[1] = 'u'; s[2] = 'm'; s[3] = 'i'; s[4] = ':'; s[5] = ' ';
    if (dht_have_data != 0U)
    {
        s[6] = (char)('0' + (dht_humi_int / 10U));
        s[7] = (char)('0' + (dht_humi_int % 10U));
        s[8] = '.';
        s[9] = (char)('0' + (dht_humi_dec % 10U));
        s[10] = ' ';
        s[11] = '%';
        s[12] = 'R';
        s[13] = 'H';
        s[14] = '\0';
    }
    else
    {
        s[6] = '-'; s[7] = '-'; s[8] = '.'; s[9] = '-';
        s[10] = ' '; s[11] = '%'; s[12] = 'R'; s[13] = 'H'; s[14] = '\0';
    }

    lcd_fill(0U, 144U, (uint16_t)(LCD_W - 1U), 167U, C_BLUE);   /* ???????? */
    lcd_str(16U, 144U, 24U, C_WHITE, C_BLUE, s);               /* ????,24 ?? */
}

/* ? DHT11 ??? */
static void ui_status(const char *s)
{
    lcd_fill(0U, 200U, (uint16_t)(LCD_W - 1U), 223U, C_BLUE);   /* ???? */
    lcd_str(16U, 208U, 16U, C_WHITE, C_BLUE, s);               /* ????,16 ?? */
}

/* ????????:??“??”?????,?????????? */
static void ui_task(void)
{
    uint8_t d;                                     /* ???????? */

    if (date_fresh != 0U)                          /* ????:????????? */
    {
        date_fresh = 0U;
        ui_date();
        ui_time();
    }
    else
    {
        if (day_changed != 0U)                     /* ????:???????? */
        {
            day_changed = 0U;
            ui_date();
        }
        if (sec_flag != 0U)                       /* ?????,???? */
        {
            sec_flag = 0U;
            ui_time();
        }
    }

    if (last_sec_drawn != g_now.sec)               /* ??????????,????? */
    {
        last_sec_drawn = g_now.sec;

        d = (uint8_t)(g_now.hour / 10U);  seg_digits[0] = d;   /* ???? */
        d = (uint8_t)(g_now.hour % 10U);  seg_digits[1] = d;   /* ????,???? */
        d = (uint8_t)(g_now.min / 10U);   seg_digits[2] = d;   /* ???? */
        d = (uint8_t)(g_now.min % 10U);   seg_digits[3] = d;   /* ????,???? */
        d = (uint8_t)(g_now.sec / 10U);   seg_digits[4] = d;   /* ???? */
        d = (uint8_t)(g_now.sec % 10U);   seg_digits[5] = d;   /* ???? */
    }

    if (dht_new != 0U)                             /* DHT11 ????? */
    {
        dht_new = 0U;
        ui_dht();                                  /* ?????? */
        if (dht_status == 0U)
        {
            ui_status("DHT11: OK");                /* ?? */
        }
        else if (dht_status == 1U)
        {
            ui_status("DHT11: TIMEOUT");           /* ??,??????? */
        }
        else if (dht_status == 2U)
        {
            ui_status("DHT11: WIDTH BAD");         /* ??????? */
        }
        else
        {
            ui_status("DHT11: SUM ERROR");         /* ????? */
        }
    }
}

/* =============================================================================
 * ????:PE0 ???PE1 ???PE2 ??(????,????,20 ms ??)
 * ===========================================================================*/

static void key_task(void)
{
#if (KEY_ADJUST_EN != 0U)
    static uint32_t last_ms = 0U;                  /* ??????? */
    static uint8_t  last_h = 1U, last_m = 1U, last_s = 1U;   /* ????,1=?? */

    uint8_t h, m, s;                               /* ???? */

    if ((tick_ms - last_ms) < KEY_DEB_MS)          /* ? 20 ms ????? */
    {
        return;
    }
    last_ms = tick_ms;

    h = (uint8_t)(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET);  /* 1 ???? */
    m = (uint8_t)(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1) == GPIO_PIN_RESET);
    s = (uint8_t)(HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2) == GPIO_PIN_RESET);

    if ((h != 0U) && (last_h == 0U))               /* ??:??????,????? */
    {
        g_now.hour = (uint8_t)((g_now.hour + 1U) % 24U);    /* ? 1 ??,? 24 ? 0 */
        sec_flag = 1U;                             /* ??????? */
    }
    if ((m != 0U) && (last_m == 0U))               /* ?? */
    {
        g_now.min = (uint8_t)((g_now.min + 1U) % 60U);      /* ? 1 ?? */
        sec_flag = 1U;
    }
    if ((s != 0U) && (last_s == 0U))               /* ?? */
    {
        g_now.sec = 0U;                            /* ???,???? */
        ms_in_sec = 0U;
        sec_flag = 1U;
    }

    last_h = h;                                    /* ?????? */
    last_m = m;
    last_s = s;
#endif
}

/* =============================================================================
 * ??main
 * ===========================================================================*/

int main(void)
{
    HAL_Init();                                            /* HAL ???,SysTick 1 ms */
    SystemClock_Config();                                  /* HSE 8 MHz ? PLL ? 168 MHz */

    MX_GPIO_Init();                                        /* gpio.c ??:???PC13 ? */
    __HAL_RCC_FSMC_CLK_ENABLE();                            /* ??:?? FSMC(AHB3)??,? MspInit ?? */
    MX_FSMC_Init();                                        /* fsmc.c ??:NE3 ??? / NE4 LCD */
    MX_TIM6_Init();                                        /* tim.c ??:TIM6 = 1 ms ?? */
    MX_TIM7_Init();                                        /* tim.c ??:TIM7 = 1 ms ?? */
    MX_USART1_UART_Init();                                 /* usart.c ??:115200 8N1 */

    /* ??????????:EXTI15_10=1,USART1=5,TIM6=5,TIM7=6 */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1U, 0U);         /* DHT11 ????? */
    HAL_NVIC_SetPriority(USART1_IRQn,   5U, 0U);          /* ????? */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 5U, 0U);          /* 1 ms ?? */
    HAL_NVIC_SetPriority(TIM7_IRQn,     6U, 0U);          /* ????? */
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);                    /* ?????? */
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);

    dwt_init();                                            /* ?? DWT,? DHT11 ??? */

    lcd_init();                                            /* ??? ILI9341 */
    ui_static();                                           /* ????????? */
    ui_date();                                             /* ???????? */
    ui_time();                                             /* ?????? */
    ui_dht();                                              /* ???????? */
    ui_status("DHT11: WAIT");                              /* ??????? */

    HAL_TIM_Base_Start_IT(&htim6);                         /* ?? TIM6 ???? ? 1 ms ?? */
    HAL_TIM_Base_Start_IT(&htim7);                         /* ?? TIM7 ???? ? ????? */

    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);       /* ??????????? */

    dht_next = HAL_GetTick() + DHT_FIRST_MS;                /* ???? 2.1 s ?????? */

    while (1)
    {
        app_task();                                        /* ??:??? ? ? TIME ? ? ? ACK */
        dht_task();                                        /* DHT11:??????? */
        if (dht_new != 0U)                                 /* ??????:?? ENV/ERR ? */
        {
            report_dht();
        }
        key_task();                                        /* ??:?? / ? / ? */
        ui_task();                                         /* ??:?????,???? */
    }
}

/**
 * @brief  ????:HSE 8 MHz ? PLL(M=4,N=168,P=2,Q=4) ? SYSCLK 168 MHz
 *         HCLK 168 MHz;APB1 = /4 ? 42 MHz(TIM6/TIM7 ?? 84 MHz)
 *         APB2 = /2 ? 84 MHz(USART1 ?? 84 MHz)
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();                            /* ? PWR ????????? */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);  /* 168 MHz ? Scale1 */

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;   /* ??? 8 MHz ?? */
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;                /* ?? HSE */
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;                /* ?? PLL */
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;         /* PLL ? = HSE */
    RCC_OscInitStruct.PLL.PLLM       = 4U;                        /* 8 MHz / 4 = 2 MHz */
    RCC_OscInitStruct.PLL.PLLN       = 168U;                      /* 2 MHz × 168 = 336 MHz */
    RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV2;             /* 336 / 2 = 168 MHz */
    RCC_OscInitStruct.PLL.PLLQ       = 4U;                        /* 336 / 4 = 84 MHz,USB ? */
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();                                   /* ?????????? */
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;    /* ?????? PLL */
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;            /* HCLK 168 MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;              /* PCLK1 42 MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;              /* PCLK2 84 MHz */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        Error_Handler();                                   /* 168 MHz ?? 5 ????? */
    }
}

/* =============================================================================
 * ??HAL ??(???????,don't touch stm32f4xx_it.c)
 * ===========================================================================*/

/* ??????:?? + ?????????;????????,??? */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)                 /* ??? USART1 ??? */
    {
        rxq_push(rx_byte);                         /* ??? */
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);  /* ?????,???????? */
    }
}

/* ????:????????,??????????? */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uart_errors++;                             /* ????? */
        (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1U);  /* ???? */
    }
}

/* ???????:TIM6 ?? + ??,TIM7 ?????? */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)                    /* 1 ms ?? */
    {
        tick_ms++;                                 /* ????,???? DHT ??? */
        ms_in_sec++;                               /* ?????? */
        if (ms_in_sec >= 1000U)                    /* ? 1000 ms ?? 1 ? */
        {
            ms_in_sec = 0U;
            clock_inc_1s();                        /* ??????? */
            sec_flag = 1U;                         /* ????????? */
        }
    }
    else if (htim->Instance == TIM7)               /* 1 ms ??,?????? */
    {
        seg_scan_step();
    }
    else
    {
        /* ???????? */
    }
}

/* EXTI ??(PC13,???):??????????,????????? */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t now;                                  /* ?????? */
    uint32_t w_us;                                 /* ??????????(µs) */
    uint8_t  level;                                /* ?????? */

    if (GPIO_Pin != DHT_PIN)                       /* ??? PC13 */
    {
        return;
    }
    if (dht_state != 2U)                           /* ??“????”??????? */
    {
        return;
    }

    now   = DWT->CYCCNT;                           /* ?????,25 MHz ????? 10 ms ??? */
    level = (uint8_t)(HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET);  /* 1=? */

    if (level != 0U)                               /* ???:?????????? */
    {
        w_us = (now - dht_fall_cyc) / us_div;      /* ????? */
        if ((dht_resp_seen == 0U) && (w_us >= DHT_RESP_LOW_US))
        {
            dht_resp_seen = 1U;                    /* 80 µs ??? = ??????? */
        }
        dht_rise_cyc = now;                        /* ?????????? */
    }
    else                                           /* ???:????????? */
    {
        w_us = (now - dht_rise_cyc) / us_div;      /* ????? */
        dht_fall_cyc = now;                        /* ?????????? */

        if (dht_resp_seen == 0U)
        {
            return;                                /* ???????????,?? */
        }
        if (dht_resp_done == 0U)
        {
            dht_resp_done = 1U;                    /* ??? 80 µs ??????,???? */
            return;
        }
        if (w_us > 120U)                           /* ???? DHT11 ???,?????? */
        {
            dht_status = 2U;
            return;
        }
        dht_bit_in((uint8_t)(w_us >= DHT_BIT_US)); /* ? ? 1,? ? 0,? MSB ?? */
    }
}

/**
 * @brief  ????:???????????????,tim.c ?????
 */
void Error_Handler(void)
{
    __disable_irq();                               /* ????,????????? */
    while (1)
    {
    }
}