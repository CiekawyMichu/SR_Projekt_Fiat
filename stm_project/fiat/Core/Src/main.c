/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dac.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "rt16e.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ID_STATUS        0x100u   /* frame we send periodically            */
#define ID_COMMAND       0x200u   /* frame we accept: byte0 bit0 = LED     */
#define TX_PERIOD_MS     100u
#define PRINT_PERIOD_MS  1000u

/* PWM wskaznika paliwa: TIM4_CH1 na PB6 */
#define PWM_MAX          1000u    /* 1000 = 100.0 % wypelnienia           */
#define PWM_STEP         50u      /* krok +/- z terminala: 5 %            */
#define FUEL_FULL_VALUE  100.0    /* wartosc 'fuel' z CAN dla 4/4         */

/* KALIBRACJA PWM: wypelnienie (w promilach) dla 0, 1/4, 1/2, 3/4, 4/4 */
#define FUEL_DUTY_TABLE  { 500u, 575u, 650u, 800u, 1000u }
#define PWM_FINE_STEP    10u      /* krok . / , z terminala: 1 %          */

/* DAC wskaznika Wsk_3_DAC (12-bit: 0..4095, PA5 = DAC_CHANNEL_2) */
#define WSK3_DAC_CHANNEL     DAC_CHANNEL_2
#define WSK3_DAC_MAX         4095u
#define WSK3_DAC_STEP        205u     /* krok ] / [ z terminala: ~5 %     */
#define WSK3_DAC_FINE_STEP   41u      /* krok } / { z terminala: ~1 %     */
#define WSK3_MIN_VALUE       0        /* min wartosc sygnalu CAN          */
#define WSK3_MAX_VALUE       8191     /* max wartosc sygnalu CAN          */

/* KALIBRACJA DAC: wartosci 12-bit (0..4095) dla 0%, 25%, 50%, 75%, 100% skali */
#define WSK3_DAC_TABLE       { 0u, 1024u, 2048u, 3072u, 4095u }
/* KALIBRACJA PWM silnika: wypelnienie (0..1000) dla 0%, 25%, 50%, 75%, 100% */
#define MOTOR_PWM_TABLE      { 0u, 250u, 500u, 750u, 1000u }

/* PWM silnika: TIM1_CH1 */
#define MOTOR_PWM_MAX        1000u    /* 1000 = 100.0 % wypelnienia       */
#define SPEED_FULL_VALUE  180.0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t  periodic_tx = 0;
static uint8_t  tx_counter  = 0;
static uint8_t  led_state   = 0;

static uint32_t n_queued, n_full, n_sent, n_aborted, n_rx;
static uint32_t last_tx_ms, last_print_ms;

static CAN_RxHeaderTypeDef last_rxh;
static uint8_t             last_rxd[8];
static uint8_t             have_rx;
static uint16_t spi_state = 0;
static uint16_t fuel_duty = 0;
static uint8_t  fuel_from_can = 1;   /* 0 = sterowanie reczne */

static uint16_t wsk3_dac_val = 0;
static uint8_t  wsk3_from_can = 1;   /* 0 = sterowanie reczne */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void print_message_gauges(struct rt16e_gauges_t *data);
static void spi_write(uint16_t value);

/* TIM4 (skonfigurowany w CubeMX): 80 MHz / 4 / 1000 = 20 kHz (nieslyszalne) */
static void fuel_pwm_init(void)
{
  __HAL_TIM_SET_PRESCALER(&htim4, 4 - 1);
  __HAL_TIM_SET_AUTORELOAD(&htim4, PWM_MAX - 1);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);   /* zaladuj preskaler */

  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
}

static void fuel_pwm_set(uint32_t duty)
{
  if (duty > PWM_MAX) duty = PWM_MAX;
  fuel_duty = (uint16_t)duty;
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, duty);
}

/* Poziom paliwa 0..1 -> wypelnienie, interpolacja miedzy punktami tabeli */
static uint32_t fuel_level_to_duty(double level)
{
  printf("Setting level %f\r\n", level);
  static const uint16_t tab[] = FUEL_DUTY_TABLE;
  const int last = (int)(sizeof(tab) / sizeof(tab[0])) - 1;
  double pos;
  int i;

  if (level < 0.0) level = 0.0;
  if (level > 1.0) level = 1.0;

  pos = level * last;
  i = (int)pos;
  if (i >= last) return tab[last];

  return (uint32_t)(tab[i] + ((double)tab[i + 1] - tab[i]) * (pos - i) + 0.5);
}

/* Inicjalizacja przetwornika DAC dla wskaznika Wsk_3_DAC (PA5 = DAC_CHANNEL_2) */
static void wsk3_dac_init(void)
{
  if (HAL_DAC_Start(&hdac1, WSK3_DAC_CHANNEL) != HAL_OK) {
    Error_Handler();
  }
  wsk3_dac_val = 0;
  HAL_DAC_SetValue(&hdac1, WSK3_DAC_CHANNEL, DAC_ALIGN_12B_R, wsk3_dac_val);
}

static void wsk3_dac_set(uint32_t val)
{
  if (val > WSK3_DAC_MAX) val = WSK3_DAC_MAX;
  wsk3_dac_val = (uint16_t)val;
  HAL_DAC_SetValue(&hdac1, WSK3_DAC_CHANNEL, DAC_ALIGN_12B_R, wsk3_dac_val);
}

/* Znormalizowany poziom 0..1 -> wartosc 12-bit DAC z interpolacja po tabeli */
static uint32_t wsk3_level_to_dac(double level)
{
  static const uint16_t tab[] = WSK3_DAC_TABLE;
  const int last = (int)(sizeof(tab) / sizeof(tab[0])) - 1;
  double pos;
  int i;

  if (level < 0.0) level = 0.0;
  if (level > 1.0) level = 1.0;

  pos = level * last;
  i = (int)pos;
  if (i >= last) return tab[last];

  return (uint32_t)(tab[i] + ((double)tab[i + 1] - tab[i]) * (pos - i) + 0.5);
}

/* Znormalizowany poziom 0..1 -> wypelnienie PWM silnika z interpolacja po tabeli */
static uint32_t motor_level_to_pwm(double level)
{
  static const uint16_t tab[] = MOTOR_PWM_TABLE;
  const int last = (int)(sizeof(tab) / sizeof(tab[0])) - 1;
  double pos;
  int i;

  if (level < 0.0) level = 0.0;
  if (level > 1.0) level = 1.0;

  pos = level * last;
  i = (int)pos;
  if (i >= last) return tab[last];

  return (uint32_t)(tab[i] + ((double)tab[i + 1] - tab[i]) * (pos - i) + 0.5);
}

/* TIM1_CH1: PWM silnika (80 MHz / 4 / 1000 = 20 kHz) */
static void motor_pwm_init(void)
{
  __HAL_TIM_SET_PRESCALER(&htim1, 400 - 1);
  __HAL_TIM_SET_AUTORELOAD(&htim1, MOTOR_PWM_MAX - 1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
  HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);

  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) {
    Error_Handler();
  }
}

static void motor_pwm_set(uint32_t duty)
{
  if (duty > MOTOR_PWM_MAX) duty = MOTOR_PWM_MAX;

  double motor_pwm_tmp = (uint16_t)duty;
  printf("Waluu %lu %ld\r\n", (unsigned long)motor_pwm_tmp,duty);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, motor_pwm_tmp);
}

int _write(int file, char *ptr, int len)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, (uint16_t)len, 50);
  return len;
}

static void uart_print(const char *s)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void led_set(uint8_t on)
{
  led_state = on ? 1u : 0u;
  HAL_GPIO_WritePin(LD_GRN_GPIO_Port, LD_GRN_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void update_dashboard_lamps(
    const struct rt16e_dashboard_lamps_t *lamps)
{
    uint16_t state = 0;

    state |= (lamps->ac  & 1U) << 0;
    state |= (lamps->battery_warning  & 1U) << 1;
    state |= (lamps->brake_fluid_warning  & 1U) << 2;
    state |= (lamps->choke  & 1U) << 3;
    state |= (lamps->dashboard_lighting  & 1U) << 4;
    state |= (lamps->fog_lights  & 1U) << 5;
    state |= (lamps->high_beam  & 1U) << 6;
    state |= (lamps->parking_brake  & 1U) << 7;

    state |= (lamps->indicators  & 1U) << 8;
    state |= (lamps->low_fuel & 1U) << 9;
    state |= (lamps->oil_warning & 1U) << 10;
    state |= (lamps->position_lights & 1U) << 11;
    state |= (lamps->seatbelt_warning & 1U) << 12;
    state |= (lamps->window_heater & 1U) << 13;
    state |= (lamps->hazards & 1U) << 14;
    state |= (lamps->spare1  & 1U) << 15;

    spi_write(state);
}

static const char *mode_name(uint32_t m)
{
  switch (m) {
    case CAN_MODE_NORMAL:          return "NORMAL";
    case CAN_MODE_LOOPBACK:        return "LOOPBACK";
    case CAN_MODE_SILENT:          return "SILENT";
    case CAN_MODE_SILENT_LOOPBACK: return "SILENT_LOOPBACK";
    default:                       return "?";
  }
}

/* Accept every frame into FIFO0, then start the CAN peripheral */
static void can_start(void)
{
  CAN_FilterTypeDef f = {0};

  f.FilterBank           = 0;
  f.FilterMode           = CAN_FILTERMODE_IDMASK;
  f.FilterScale          = CAN_FILTERSCALE_32BIT;
  f.FilterIdHigh         = 0;
  f.FilterIdLow          = 0;
  f.FilterMaskIdHigh     = 0;
  f.FilterMaskIdLow      = 0;
  f.FilterFIFOAssignment = CAN_RX_FIFO0;
  f.FilterActivation     = ENABLE;
  f.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) {
    uart_print("CAN filter config failed\r\n");
    return;
  }
  if (HAL_CAN_Start(&hcan1) != HAL_OK) {
    uart_print("CAN start failed\r\n");
  }
}

/* Change the CAN test mode at run time (normal / loopback / silent) */
static void can_set_mode(uint32_t mode)
{
  char buf[64];

  HAL_CAN_Stop(&hcan1);
  hcan1.Init.Mode = mode;
  if (HAL_CAN_Init(&hcan1) != HAL_OK) {
    uart_print("CAN re-init failed\r\n");
    return;
  }
  can_start();
  snprintf(buf, sizeof(buf), "CAN mode: %s\r\n", mode_name(mode));
  uart_print(buf);
}

/* Queue one standard frame. If all mailboxes are stuck (nobody ACKs), count it
   and abort the stuck requests so the next attempt starts fresh. */
static int can_send(uint32_t id, const uint8_t *data, uint8_t len)
{
  CAN_TxHeaderTypeDef h = {0};
  uint32_t mailbox;

  h.StdId              = id;
  h.IDE                = CAN_ID_STD;
  h.RTR                = CAN_RTR_DATA;
  h.DLC                = len;
  h.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan1, &h, (uint8_t *)data, &mailbox) == HAL_OK) {
    n_queued++;
    return 1;
  }
  n_full++;
  HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
  return 0;
}

/* Count frames that were really sent (ACKed) versus aborted */
static void can_poll_tx(void)
{
  static const uint32_t rqcp[3] = { CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2 };
  static const uint32_t txok[3] = { CAN_TSR_TXOK0, CAN_TSR_TXOK1, CAN_TSR_TXOK2 };
  uint32_t tsr = CAN1->TSR;

  for (int i = 0; i < 3; i++) {
    if (tsr & rqcp[i]) {
      if (tsr & txok[i]) n_sent++; else n_aborted++;
      CAN1->TSR = rqcp[i];            /* write 1 to clear */
    }
  }
}

static void can_receive(void)
{
  while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
    CAN_RxHeaderTypeDef rh;
    uint8_t rd[8] = {0};

    if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rh, rd) != HAL_OK) {
      break;
    }
    n_rx++;
    last_rxh = rh;
    memcpy(last_rxd, rd, 8);
    have_rx = 1;

    if (rh.IDE == CAN_ID_STD && rh.StdId == ID_COMMAND && rh.DLC >= 1) {
      led_set(rd[0] & 1u);
    }

    if (rh.IDE == CAN_ID_STD && rh.StdId == RT16E_GAUGES_FRAME_ID && rh.DLC == RT16E_GAUGES_LENGTH) {
      struct rt16e_gauges_t gauge_rx;
      rt16e_gauges_unpack(&gauge_rx, rd, rh.DLC);
      print_message_gauges(&gauge_rx);

      if (fuel_from_can) {
        double fuel_level = rt16e_gauges_fuel_decode(gauge_rx.fuel) / FUEL_FULL_VALUE;
        fuel_pwm_set(fuel_level_to_duty(fuel_level));
      }

      if (wsk3_from_can) {
        double val = rt16e_gauges_rpm_decode(gauge_rx.rpm);
        double rpm_level = (val - WSK3_MIN_VALUE) / (WSK3_MAX_VALUE - WSK3_MIN_VALUE);
        wsk3_dac_set(wsk3_level_to_dac(rpm_level));
      }

      double speed_level = rt16e_gauges_speed_decode(gauge_rx.speed) / SPEED_FULL_VALUE;
      printf("Spid %f\r\n",speed_level);
      motor_pwm_set(motor_level_to_pwm(speed_level));
    }

    if (rh.IDE == CAN_ID_STD && rh.StdId == RT16E_DASHBOARD_LAMPS_FRAME_ID && rh.DLC == RT16E_DASHBOARD_LAMPS_LENGTH)
    {
        struct rt16e_dashboard_lamps_t lamps_rx;
        if (rt16e_dashboard_lamps_unpack(&lamps_rx, rd, rh.DLC) == 0)
        {
            update_dashboard_lamps(&lamps_rx);
        }
    }
  }
}

static void print_help(void)
{
  uart_print("Commands:\r\n"
             "  1 / 0  green LED on / off\r\n"
             "  c      send CAN 0x200 that toggles the LED (works in loopback)\r\n"
             "  p      periodic CAN TX (0x100 every 100 ms) on/off\r\n"
             "  n      CAN normal mode\r\n"
             "  l      CAN loopback mode (no bus needed)\r\n"
             "  s      CAN silent mode (listen only, never drives the bus)\r\n"
             "  + / -  fuel PWM +5% / -5% (manual)\r\n"
             "  . / ,  fuel PWM +1% / -1% (manual)\r\n"
             "  g      fuel PWM controlled by CAN again\r\n"
             "  ] / [  Wsk_3_DAC +5% / -5% (manual)\r\n"
             "  } / {  Wsk_3_DAC +1% / -1% (manual)\r\n"
             "  d      Wsk_3_DAC controlled by CAN again\r\n"
             "  h      this help\r\n");
}

static void spi_write(uint16_t value)
{
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET);

    if (HAL_SPI_Transmit(&hspi1, (uint8_t *)&value, 1, 100)
        != HAL_OK)
    {
        uart_print("SPI error\r\n");
        return;
    }

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET);

    spi_state = value;
}

static void spi_next_bit(void)
{
    spi_state <<= 1;

    if (spi_state == 0)
        spi_state = 1;

    spi_write(spi_state);

    char buf[64];
    snprintf(buf, sizeof(buf), "SPI: 0x%04X\r\n",
             (unsigned int)spi_state);
    uart_print(buf);
}

static void serial_poll(void)
{
  uint8_t c;
  uint8_t d[1];

  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
    __HAL_UART_CLEAR_OREFLAG(&huart2);
  }
  if (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
    return;
  }
  c = (uint8_t)(huart2.Instance->RDR & 0xFFu);

  switch (c) {
    case '1': led_set(1); uart_print("LED on\r\n");  break;
    case '0': led_set(0); uart_print("LED off\r\n"); break;
    case 'c':
      d[0] = led_state ? 0u : 1u;
      can_send(ID_COMMAND, d, 1);
      uart_print("sent 0x200 LED toggle frame\r\n");
      break;
    case 'p':
      periodic_tx = !periodic_tx;
      uart_print(periodic_tx ? "periodic TX on\r\n" : "periodic TX off\r\n");
      break;
    case 'n': can_set_mode(CAN_MODE_NORMAL);   break;
    case 'l': can_set_mode(CAN_MODE_LOOPBACK); break;
    case 's': can_set_mode(CAN_MODE_SILENT);   break;
    case 'h':
    case '?': print_help(); break;
    case '\r':
    case '\n': break;
    case 'b':
        spi_next_bit();
        break;

    case 'a':
        spi_state = 0xFFFF;
        spi_write(spi_state);
        uart_print("SPI: All outputs ON\r\n");
        break;

    case 'z':
        spi_state = 0x0000;
        spi_write(spi_state);
        uart_print("SPI: All outputs OFF\r\n");
        break;

    case 'r':
        spi_state = 0x0001;
        spi_write(spi_state);
        uart_print("SPI: Reset to first bit\r\n");
        break;

    case '+':
    case '-':
    case '.':
    case ',': {
        char buf[48];
        uint32_t duty = fuel_duty;
        uint32_t step = (c == '+' || c == '-') ? PWM_STEP : PWM_FINE_STEP;
        if (c == '+' || c == '.') duty += step;
        else                      duty = (duty > step) ? duty - step : 0u;
        fuel_from_can = 0;
        fuel_pwm_set(duty);
        snprintf(buf, sizeof(buf), "Fuel PWM: %u.%u %%\r\n",
                 (unsigned)(fuel_duty / 10u), (unsigned)(fuel_duty % 10u));
        uart_print(buf);
        break;
    }

    case 'g':
        fuel_from_can = 1;
        uart_print("Fuel PWM: CAN control\r\n");
        break;

    case ']':
    case '[':
    case '}':
    case '{': {
        char buf[64];
        uint32_t val = wsk3_dac_val;
        uint32_t step = (c == ']' || c == '[') ? WSK3_DAC_STEP : WSK3_DAC_FINE_STEP;
        if (c == ']' || c == '}') val += step;
        else                      val = (val > step) ? val - step : 0u;
        wsk3_from_can = 0;
        wsk3_dac_set(val);
        uint32_t mv = (wsk3_dac_val * 3300u) / WSK3_DAC_MAX;
        snprintf(buf, sizeof(buf), "Wsk_3_DAC: %u / 4095 (%lu mV)\r\n",
                 (unsigned)wsk3_dac_val, (unsigned long)mv);
        uart_print(buf);
        break;
    }

    case 'd':
        wsk3_from_can = 1;
        uart_print("Wsk_3_DAC: CAN control\r\n");
        break;

    default:  uart_print("unknown command, h = help\r\n"); break;
  }
}

static void print_status(void)
{
  char buf[128];
  uint32_t esr = CAN1->ESR;
  int n;

  snprintf(buf, sizeof(buf),
           "[%s] queued=%lu sent=%lu aborted=%lu full=%lu rx=%lu free=%lu led=%u dac=%u\r\n",
           mode_name(hcan1.Init.Mode),
           (unsigned long)n_queued, (unsigned long)n_sent, (unsigned long)n_aborted,
           (unsigned long)n_full, (unsigned long)n_rx,
           (unsigned long)HAL_CAN_GetTxMailboxesFreeLevel(&hcan1),
           (unsigned)led_state,
           (unsigned)wsk3_dac_val);
  uart_print(buf);

  snprintf(buf, sizeof(buf), "     TEC=%lu REC=%lu LEC=%lu%s%s\r\n",
           (unsigned long)((esr >> 16) & 0xFFu),
           (unsigned long)(esr >> 24),
           (unsigned long)((esr >> 4) & 7u),
           (esr & 0x4u) ? " BUSOFF" : "",
           (esr & 0x2u) ? " ERR-PASSIVE" : "");
  uart_print(buf);

  if (have_rx) {
    n = snprintf(buf, sizeof(buf), "     last rx: id=0x%03lX dlc=%lu data:",
                 (unsigned long)last_rxh.StdId, (unsigned long)last_rxh.DLC);
    for (uint32_t i = 0; i < last_rxh.DLC && i < 8u; i++) {
      n += snprintf(buf + n, sizeof(buf) - (size_t)n, " %02X", last_rxd[i]);
    }
    snprintf(buf + n, sizeof(buf) - (size_t)n, "\r\n");
    uart_print(buf);
  }
}

/* Everything the program does, called from the main loop */
static void app_step(void)
{
  uint32_t now = HAL_GetTick();

  serial_poll();
  can_poll_tx();
  can_receive();

  if (periodic_tx && (now - last_tx_ms >= TX_PERIOD_MS)) {
    uint8_t d[8] = { tx_counter, led_state, 0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00 };
    last_tx_ms = now;
    if (can_send(ID_STATUS, d, 8)) {
      tx_counter++;
    }
  }

  if (now - last_print_ms >= PRINT_PERIOD_MS) {
    last_print_ms = now;
    print_status();
  }
}

// ------------------------------------------------------------------------------------------------ //
// ------------------------------------------------------------------------------------------------ //
// ------------------------------------------------------------------------------------------------ //

void print_message_gauges(struct rt16e_gauges_t *data){
	char buf[96];
	double dec[4];
	dec[0]=rt16e_gauges_fuel_decode(data->fuel);
	dec[1]=rt16e_gauges_oil_temp_decode(data->oil_temp);
	dec[2]=rt16e_gauges_rpm_decode(data->rpm);
	dec[3]=rt16e_gauges_speed_decode(data->speed);
	snprintf(buf, sizeof(buf), "Fuel:%f\r\nOil temp: %f\r\nRpm: %f\r\nSpeed: %f\r\n",dec[0],dec[1],dec[2],dec[3]);
	uart_print("Received Gauge data:\r\n");
	uart_print(buf);
}

// ------------------------------------------------------------------------------------------------ //
// ------------------------------------------------------------------------------------------------ //
// ------------------------------------------------------------------------------------------------ //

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
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  MX_DAC1_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  fuel_pwm_init();
  wsk3_dac_init();
  motor_pwm_init();
  {
    char buf[96];

    uart_print("\r\n=== STM32L476G-DISCO serial + CAN test ===\r\n");

    /* Lock the MSI to the 32.768 kHz crystal so the CAN bit rate is accurate */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSERDY)) {
      HAL_RCCEx_EnableMSIPLLMode();
      uart_print("MSI PLL mode on (locked to LSE)\r\n");
    } else {
      uart_print("WARNING: LSE not running, MSI is uncalibrated, CAN bit rate may be off\r\n");
      uart_print("         enable LSE in CubeMX (RCC > Low Speed Clock)\r\n");
    }

    snprintf(buf, sizeof(buf), "PCLK1 = %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK1Freq());
    uart_print(buf);

    can_start();
    snprintf(buf, sizeof(buf), "CAN mode: %s\r\n", mode_name(hcan1.Init.Mode));
    uart_print(buf);
    print_help();

    last_tx_ms    = HAL_GetTick();
    last_print_ms = HAL_GetTick();
  }
  spi_write(0x0000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    app_step();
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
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

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
