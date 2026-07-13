#include <Arduino.h>
#include <SimpleFOC.h>

#include "led.h"

namespace {

constexpr int kEncoderPinA = PC6;  // TIM3_CH1
constexpr int kEncoderPinB = PC7;  // TIM3_CH2
constexpr int kEncoderPinZ = PC8;  // TIM3_CH3

// Encoder specification: 1024 lines (PPR) and 4096 quadrature counts (CPR)
// per motor revolution. SimpleFOC multiplies PPR by four in quadrature mode.
constexpr float kEncoderPulsesPerMotorTurn = 1024.0f;
constexpr float kEncoderCountsPerMotorTurn =
    kEncoderPulsesPerMotorTurn * 4.0f;

constexpr float kGearRatio = 4554.0f / 130.0f;
constexpr float kRadiansToDegrees = 180.0f / PI;
constexpr uint32_t kReportPeriodMs = 100;

// Board schematic: USART2_RX = PB4 and USART2_TX = PB3. Do not use the
// generic board's default Serial mapping (PA3/PA2), which conflicts with the
// OPAMP1 current-sense signals on this board.
HardwareSerial debug_serial(PB4, PB3);

Encoder encoder(kEncoderPinA, kEncoderPinB, kEncoderPulsesPerMotorTurn,
                kEncoderPinZ);

void handleEncoderA() {
  encoder.handleA();
}

void handleEncoderB() {
  encoder.handleB();
}

void handleEncoderZ() {
  encoder.handleIndex();
}

}  // namespace

void setup() {
  led_init();

  debug_serial.begin(115200);

  encoder.quadrature = Quadrature::ON;
  encoder.pullup = Pullup::USE_EXTERN;
  encoder.init();
  encoder.enableInterrupts(handleEncoderA, handleEncoderB, handleEncoderZ);

  debug_serial.println("Encoder-only position test");
  debug_serial.println(
      "motor_count,motor_deg,output_turn,output_deg,index_found");
}

void loop() {
  encoder.update();

  static uint32_t last_report_ms = 0;
  const uint32_t now_ms = millis();
  if (now_ms - last_report_ms < kReportPeriodMs) {
    return;
  }
  last_report_ms = now_ms;

  const float motor_angle_rad = encoder.getAngle();
  const long motor_count =
      lroundf(motor_angle_rad * kEncoderCountsPerMotorTurn / _2PI);
  const float motor_angle_deg = motor_angle_rad * kRadiansToDegrees;
  const float output_turns = motor_angle_rad / (_2PI * kGearRatio);
  const float output_angle_deg = motor_angle_deg / kGearRatio;

  debug_serial.print(motor_count);
  debug_serial.print(',');
  debug_serial.print(motor_angle_deg, 3);
  debug_serial.print(',');
  debug_serial.print(output_turns, 6);
  debug_serial.print(',');
  debug_serial.print(output_angle_deg, 3);
  debug_serial.print(',');
  debug_serial.println(encoder.needsSearch() ? 0 : 1);

  led_toggle(Led::Led2);
}

extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {};

  // Run the STM32G431 at 170 MHz from the external 8 MHz crystal.
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }

  HAL_RCC_EnableCSS();
}
