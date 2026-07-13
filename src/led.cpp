#include "led.h"

#include <Arduino.h>

namespace {

struct LedGpio {
  GPIO_TypeDef *port;
  uint16_t pin;
};

LedGpio led_gpio(Led led) {
  switch (led) {
    case Led::Led2:
      return {GPIOB, GPIO_PIN_5};
    case Led::Led3:
      return {GPIOC, GPIO_PIN_14};
  }

  return {GPIOB, GPIO_PIN_5};
}

}  // namespace

void led_init() {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  // Set the output latches high before changing the pin mode, preventing a
  // brief active-low flash during initialization.
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, GPIO_PIN_SET);

  GPIO_InitTypeDef GPIO_InitStruct = {};
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_14;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void led_set(Led led, bool on) {
  const LedGpio gpio = led_gpio(led);
  HAL_GPIO_WritePin(gpio.port, gpio.pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool led_is_on(Led led) {
  const LedGpio gpio = led_gpio(led);
  return HAL_GPIO_ReadPin(gpio.port, gpio.pin) == GPIO_PIN_RESET;
}

void led_toggle(Led led) {
  const LedGpio gpio = led_gpio(led);
  HAL_GPIO_TogglePin(gpio.port, gpio.pin);
}
