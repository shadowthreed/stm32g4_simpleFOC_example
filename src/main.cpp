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
constexpr uint32_t kReportPeriodMs = 250;

constexpr int kMotorPolePairs = 1;
constexpr float kBusVoltage = 12.0f;
constexpr float kInitialOpenLoopVoltage = 0.4f;
constexpr float kMaximumOpenLoopVoltage = 1.2f;
constexpr float kOpenLoopMotorVelocity = 2.0f;  // Motor shaft rad/s.

// Board schematic: USART2_RX = PB4 and USART2_TX = PB3. Do not use the
// generic board's default Serial mapping (PA3/PA2), which conflicts with the
// OPAMP1 current-sense signals on this board.
HardwareSerial debug_serial(PB4, PB3);

Encoder encoder(kEncoderPinA, kEncoderPinB, kEncoderPulsesPerMotorTurn,
                kEncoderPinZ);

// Board schematic phase mapping:
// U = TIM1_CH1/CH1N, V = TIM1_CH2/CH2N, W = TIM1_CH3/CH3N.
BLDCDriver6PWM driver(PA8, PB13, PA9, PA12, PA10, PB15);
BLDCMotor motor(kMotorPolePairs);

bool motor_running = false;
float target_motor_velocity = 0.0f;
float test_voltage = kInitialOpenLoopVoltage;

void handleEncoderA() {
  encoder.handleA();
}

void handleEncoderB() {
  encoder.handleB();
}

void handleEncoderZ() {
  encoder.handleIndex();
}

void stopMotor() {
  target_motor_velocity = 0.0f;
  motor_running = false;
  motor.disable();
  debug_serial.println("STOP: power stage disabled");
}

void startMotor(float velocity) {
  target_motor_velocity = velocity;
  motor.enable();
  motor_running = true;
  debug_serial.print("RUN: target motor velocity = ");
  debug_serial.print(target_motor_velocity, 3);
  debug_serial.println(" rad/s");
}

void setTestVoltage(float voltage) {
  if (motor_running) {
    debug_serial.println("STOP first, then select a voltage level");
    return;
  }

  test_voltage = voltage;
  motor.voltage_limit = test_voltage;
  debug_serial.print("Test voltage = ");
  debug_serial.print(test_voltage, 1);
  debug_serial.println(" V");
}

void processCommand() {
  while (debug_serial.available() > 0) {
    switch (debug_serial.read()) {
      case 'f':
      case 'F':
        startMotor(kOpenLoopMotorVelocity);
        break;
      case 'r':
      case 'R':
        startMotor(-kOpenLoopMotorVelocity);
        break;
      case 's':
      case 'S':
        stopMotor();
        break;
      case '1':
        setTestVoltage(0.4f);
        break;
      case '2':
        setTestVoltage(0.8f);
        break;
      case '3':
        setTestVoltage(1.2f);
        break;
      case '\r':
      case '\n':
        break;
      default:
        debug_serial.println(
            "Commands: f=forward, r=reverse, s=stop, 1/2/3=voltage");
        break;
    }
  }
}

}  // namespace

void setup() {
  led_init();

  debug_serial.begin(115200);

  encoder.quadrature = Quadrature::ON;
  encoder.pullup = Pullup::USE_EXTERN;
  encoder.init();
  encoder.enableInterrupts(handleEncoderA, handleEncoderB, handleEncoderZ);

  driver.voltage_power_supply = kBusVoltage;
  driver.voltage_limit = kMaximumOpenLoopVoltage;
  driver.pwm_frequency = 25000;
  driver.dead_zone = 0.02f;
  if (!driver.init()) {
    debug_serial.println("ERROR: 6-PWM driver init failed");
    while (true) {
      led_toggle(Led::Led3);
      delay(100);
    }
  }

  motor.linkDriver(&driver);
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = test_voltage;
  if (!motor.init()) {
    debug_serial.println("ERROR: motor init failed");
    driver.disable();
    while (true) {
      led_toggle(Led::Led3);
      delay(100);
    }
  }

  // motor.init() enables the driver, so explicitly return to a safe stopped
  // state. Rotation is only permitted after a serial command.
  motor.disable();

  debug_serial.println("Low-voltage open-loop phase test");
  debug_serial.println(
      "Commands: f=forward, r=reverse, s=stop, 1=0.4V, 2=0.8V, 3=1.2V");
  debug_serial.println("Power stage is disabled; send f or r to start.");
  debug_serial.println(
      "run,target_rad_s,test_voltage,openloop_angle,dc_u,dc_v,dc_w,"
      "motor_count,output_deg,index_found");
}

void loop() {
  processCommand();

  if (motor_running) {
    // SimpleFOC 2.4 separates motion-target calculation from applying the
    // phase voltage. Both calls are required, including in open-loop mode.
    motor.loopFOC();
    motor.move(target_motor_velocity);
  }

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
  const float output_angle_deg = motor_angle_deg / kGearRatio;

  debug_serial.print(motor_running ? 1 : 0);
  debug_serial.print(',');
  debug_serial.print(target_motor_velocity, 3);
  debug_serial.print(',');
  debug_serial.print(test_voltage, 1);
  debug_serial.print(',');
  debug_serial.print(motor.shaft_angle, 3);
  debug_serial.print(',');
  debug_serial.print(driver.dc_a, 4);
  debug_serial.print(',');
  debug_serial.print(driver.dc_b, 4);
  debug_serial.print(',');
  debug_serial.print(driver.dc_c, 4);
  debug_serial.print(',');
  debug_serial.print(motor_count);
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
