#include "application_task.h"
#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include "core_cm4.h"
#include "FreeRTOS.h"
#include "task.h"
#include "pi.h"
#include "fuzzy_ts0.h"
#include "can.h"

#define TACHO_PULSES_PER_REV 1U /* Set this to the tachometer pulses per shaft revolution. */
#define TRIGGER_Pin GPIO_PIN_12
#define TRIGGER_GPIO_Port GPIOD

typedef struct
{
  uint32_t pulses;
  float rpm;
} TachoMeasurement;

TachoMeasurement Tacho_Update(void);

extern TIM_HandleTypeDef htim20;
extern FDCAN_HandleTypeDef hfdcan1;

volatile uint32_t tacho_pulse_count = 0U;
static uint32_t tacho_previous_count = 0U;
static uint32_t tacho_previous_cycle = 0U;
static uint32_t pwm_value = 2000U;
float tacho_rpm = 0.0f;
static bool trigger_active = false, trigger_active_previous = false;
float pi_result = 0.0f, result = 0.0f, pi_result_prev = 0;
uint16_t push_reference = 800U;
uint16_t push_reference_tick = 0U;
float meas_filt = 0U, alpha = 0.1f;

PI_t pi = {
    .Kp = 11.0f, .Ki = 440.0f,
    .Ts = 0.01f,
    .out_min = 0.0f, .out_max = 8500.0f,
    .integral = 0.0f,
    .filt_init = 0,
    .alpha = 0.5f
};

P2Z2_Controller ctrl = {
    .b0 = 2 * 1.60594328f, .b1 = 2 * 0.76782469f, .b2 = 2 * -0.83811860f,
    .a1 = 0.77796906f, .a2 = 0.22203094f,
    .u_min = 0.0f, .u_max = 8500.0f
};
// Dla PI
// b0 = Kp + KiTs
// b1 = −Kp 
// b2 = 0
// a1 = 1 
// a2 = 0  
/*= {
    .b0 = 15.4f, .b1 = -11.0f, .b2 = 0.0f,
    .a1 = 1.0f, .a2 = 0.0f,
    .u_min = 0.0f, .u_max = 8500.0f
};*/

TS0_Controller_t reg;

CANFrame frame = {
    .id = 0x123U,
    .id_type = FDCAN_EXTENDED_ID,
    .data_length = 3U,
    .data = {0x11U, 0x22U, 0x33U}
};

void Tacho_Init(void);
static inline void ITM_Send8(uint8_t data);
bool WD_GetTrigger1State(void);


void ApplicationTask(void *argument)
{
  (void)argument;
  TickType_t last_wake_time = xTaskGetTickCount();
  const TickType_t period_ticks = pdMS_TO_TICKS(5U);

  alpha = PI_CalcAlpha(6.0f, pi.Ts); 

  Tacho_Init();
  PI_Init(&pi);
  P2Z2_Init(&ctrl);
  TS0_Init(&reg);

  for (;;)
  {
    static uint8_t data = 0;
    data++;
    //ITM_Send8((uint8_t)(data & 0xFF));
    if (data > 250U)
    {
      data = 0U;
    }

    /*if (!CAN_SendFrame(&frame))
    {
      (void)HAL_FDCAN_GetError(&hfdcan1);
      (void)HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
      (void)hfdcan1.State;
      uint32_t tx_buffers = FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2;
      (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, tx_buffers);
    }*/

    Tacho_Update();

    if (++push_reference_tick > 250U)
    {
      push_reference_tick = 0U;
      if (push_reference < 100U)
      {
        push_reference = 100U;
      }
      else
      {
        push_reference = 9U;
      }
    }

    if(push_reference > 215) push_reference = 215;

    //result = TS0_Update(&reg, push_reference, tacho_rpm);
    result = P2Z2_Run(&ctrl, (float)(push_reference - tacho_rpm));
    //result = TS0_Update(&reg, push_reference, pi_result);
    //pi_result = (result / 8500.0f) * ((float)1061 * 40.0f / 24.0f);
    //pi_result = Filter(alpha, pi_result_prev, pi_result);
    //pi_result_prev = pi_result;

    pwm_value = (uint32_t)result;
    if (WD_GetTrigger1State())
    {
      if (trigger_active_previous == true)
      {
        trigger_active = true;
        if (pwm_value < 8500U)
        {
          __HAL_TIM_SET_COMPARE(&htim20, TIM_CHANNEL_4, pwm_value);
        }
        else
        {
          __HAL_TIM_SET_COMPARE(&htim20, TIM_CHANNEL_4, 8500U);
        }
      }
      else
      {
        trigger_active_previous = true;
      }
    }
    else
    {
      if (trigger_active_previous == false)
      {
        trigger_active = false;
        __HAL_TIM_SET_COMPARE(&htim20, TIM_CHANNEL_4, 0U);
      }
      else
      {
        trigger_active_previous = false;
      }
    }
    size_t freeHeap = xPortGetFreeHeapSize();
    size_t minHeap  = xPortGetMinimumEverFreeHeapSize();
    vTaskDelayUntil(&last_wake_time, period_ticks);
  }
}

void Tacho_Init(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  tacho_pulse_count = 0U;
  tacho_previous_count = 0U;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  tacho_previous_cycle = DWT->CYCCNT;
  tacho_rpm = 0.0f;
  __set_PRIMASK(primask);
}


uint32_t measurement_diff;

TachoMeasurement Tacho_Update(void)
{
  TachoMeasurement measurement = {0U, tacho_rpm};
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t pulse_count = tacho_pulse_count;
  __set_PRIMASK(primask);

  uint32_t now = DWT->CYCCNT;
  uint32_t elapsed_cycles = now - tacho_previous_cycle;
  if (elapsed_cycles == 0U)
  {
    return measurement;
  }

  measurement.pulses = pulse_count - tacho_previous_count;
  measurement_diff = measurement.pulses;
  tacho_rpm = ((float)measurement.pulses * 23.0f * (float)SystemCoreClock) /
              ((float)TACHO_PULSES_PER_REV * (float)elapsed_cycles * 1000.0f);
  measurement.rpm = tacho_rpm;
  tacho_previous_count = pulse_count;
  tacho_previous_cycle = now;

  return measurement;
}

bool WD_GetTrigger1State(void)
{
  return 1;
	return HAL_GPIO_ReadPin(TRIGGER_GPIO_Port, TRIGGER_Pin) == GPIO_PIN_RESET;
}

void ITM_Send8(uint8_t data)
{
    while (ITM->PORT[0].u32 == 0);
    ITM->PORT[0].u8 = data;
}