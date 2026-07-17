#include <Arduino.h>
#include <HardwareTimer.h>
#include <SimpleFOC.h>
#include <stm32g4xx_hal_opamp.h>
#include <stm32g4xx_hal_tim.h>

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
constexpr float kDriverVoltageLimit = 1.2f;
constexpr float kClosedLoopVoltageLimit = 0.8f;
constexpr float kAlignmentVoltage = 0.4f;
constexpr float kFocAlignmentVoltage = 0.8f;
constexpr float kIndexSearchVelocity = 1.0f;
constexpr float kPositionVelocityLimit = 10.0f; // Motor shaft rad/s.
constexpr float kPositionAccelerationLimit = 5.0f; // Motor shaft rad/s^2.
constexpr float kPositionTrackingGain = 1.0f;       // rad/s per rad.
constexpr float kVelocityTestLimit = 10.0f;     // Motor shaft rad/s.
constexpr float kMaximumOutputTargetDegrees = 360.0f;
constexpr float kPhaseShuntResistance = 0.06667f;
constexpr float kCurrentSenseAmplifierGain = 10.0f;
constexpr float kPhaseResistance = 0.77f;
constexpr float kPhaseInductance = 61.6e-6f;
constexpr float kCurrentLoopBandwidthHz = 100.0f;
constexpr float kCurrentLimit = 0.10f;
constexpr float kCurrentControllerP =
    kPhaseInductance * _2PI * kCurrentLoopBandwidthHz;
constexpr float kCurrentControllerI =
    kPhaseResistance * _2PI * kCurrentLoopBandwidthHz;
constexpr float kCurrentFilterTf =
    1.0f / (_2PI * kCurrentLoopBandwidthHz * 5.0f);

// Current-sense signal mapping from the board schematic. R18/R19/R20 are the
// three modified 66.67 mOhm low-side phase shunts. The OPAMPs use external
// feedback resistors, so they must run in standalone mode with external output.
constexpr int kCurrentSensePinU = PC3;  // OPAMP1_VOUT sampled by ADC.
constexpr int kCurrentSensePinV = PC4;  // OPAMP2_VOUT, diagnostic only.
constexpr int kCurrentSensePinW = PB14; // OPAMP3_VOUT sampled by ADC.

// Board schematic: USART2_RX = PB4 and USART2_TX = PB3. Do not use the
// generic board's default Serial mapping (PA3/PA2), which conflicts with the
// OPAMP1 current-sense signals on this board.
HardwareSerial debug_serial(PB4, PB3);

class Tim3EncoderSensor : public Sensor {
 public:
  Tim3EncoderSensor(float counts_per_turn, int index_pin)
      : counts_per_turn_(counts_per_turn), index_pin_(index_pin) {}

  void init() override {
    active_instance_ = this;

    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOC, &gpio);

    timer_.setup(TIM3);
    TIM_HandleTypeDef *handle = timer_.getHandle();
    handle->Init.Prescaler = 0;
    handle->Init.CounterMode = TIM_COUNTERMODE_UP;
    handle->Init.Period = 0xFFFF;
    handle->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    handle->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef config = {};
    config.EncoderMode = TIM_ENCODERMODE_TI12;
    config.IC1Polarity = TIM_ICPOLARITY_RISING;
    config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC1Prescaler = TIM_ICPSC_DIV1;
    config.IC1Filter = 4;
    config.IC2Polarity = TIM_ICPOLARITY_RISING;
    config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC2Prescaler = TIM_ICPSC_DIV1;
    config.IC2Filter = 4;

    initialized_ = HAL_TIM_Encoder_Init(handle, &config) == HAL_OK;
    if (!initialized_) return;

    TIM_IC_InitTypeDef index_config = {};
    index_config.ICPolarity = TIM_ICPOLARITY_RISING;
    index_config.ICSelection = TIM_ICSELECTION_DIRECTTI;
    index_config.ICPrescaler = TIM_ICPSC_DIV1;
    index_config.ICFilter = 4;
    initialized_ =
        HAL_TIM_IC_ConfigChannel(handle, &index_config, TIM_CHANNEL_3) == HAL_OK;
    if (!initialized_) return;

    __HAL_TIM_SET_COUNTER(handle, 0);
    timer_overflows_ = 0;
    count_offset_ = 0;
    index_found_ = false;
    timer_.setInterruptPriority(4, 0);
    timer_.attachInterrupt(handleTimerOverflow);
    timer_.attachInterrupt(3, handleIndexInterrupt);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    initialized_ =
        HAL_TIM_Encoder_Start(handle, TIM_CHANNEL_ALL) == HAL_OK;
    if (!initialized_) return;
    initialized_ = HAL_TIM_IC_Start_IT(handle, TIM_CHANNEL_3) == HAL_OK;
    if (!initialized_) return;

    // Calculate velocity over a fixed count window rather than per GPIO edge.
    min_elapsed_time = 0.005f;
    Sensor::init();
    velocity_sample_count_ = readCountAtomic();
    velocity_sample_us_ = micros();
    last_count_change_us_ = velocity_sample_us_;
    velocity_estimate_ = 0.0f;
  }

  int needsSearch() override {
    return index_found_ ? 0 : 1;
  }

  bool initialized() const {
    return initialized_;
  }

  float getVelocity() override {
    const uint32_t now_us = micros();
    const uint32_t elapsed_us = now_us - velocity_sample_us_;
    if (elapsed_us >= 5000U) {
      const int64_t count = readCountAtomic();
      const int64_t delta_count = count - velocity_sample_count_;
      if (delta_count != 0) {
        velocity_estimate_ =
            static_cast<float>(delta_count) * _2PI / counts_per_turn_ /
            (elapsed_us * 1e-6f);
        last_count_change_us_ = now_us;
      } else if (now_us - last_count_change_us_ >= 50000U) {
        velocity_estimate_ = 0.0f;
      }
      velocity_sample_count_ = count;
      velocity_sample_us_ = now_us;
    }
    return velocity_estimate_;
  }

  void handleOverflow() {
    if (__HAL_TIM_IS_TIM_COUNTING_DOWN(timer_.getHandle())) {
      timer_overflows_--;
    } else {
      timer_overflows_++;
    }
  }

  void handleIndex() {
    if (!initialized_) return;

    const int64_t count = readExtendedCountUnsafe() + count_offset_;
    const int64_t nearest_turn =
        llround(static_cast<double>(count) / counts_per_turn_);
    count_offset_ +=
        nearest_turn * static_cast<int64_t>(counts_per_turn_) - count;
    index_found_ = true;
  }

 protected:
  float getSensorAngle() override {
    noInterrupts();
    const int64_t count = readExtendedCountUnsafe() + count_offset_;
    interrupts();

    int64_t turn_count = count % static_cast<int64_t>(counts_per_turn_);
    if (turn_count < 0) turn_count += static_cast<int64_t>(counts_per_turn_);
    return _2PI * static_cast<float>(turn_count) / counts_per_turn_;
  }

 private:
  int64_t readCountAtomic() {
    noInterrupts();
    const int64_t count = readExtendedCountUnsafe() + count_offset_;
    interrupts();
    return count;
  }

  int64_t readExtendedCountUnsafe() {
    TIM_HandleTypeDef *handle = timer_.getHandle();
    int32_t overflows = timer_overflows_;
    const uint16_t counter = static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(handle));

    // Account for a rollover whose IRQ is pending but not serviced yet.
    if (__HAL_TIM_GET_FLAG(handle, TIM_FLAG_UPDATE) != RESET) {
      overflows += __HAL_TIM_IS_TIM_COUNTING_DOWN(handle) ? -1 : 1;
    }
    return static_cast<int64_t>(overflows) * 65536 + counter;
  }

  static void handleTimerOverflow() {
    if (active_instance_ != nullptr) active_instance_->handleOverflow();
  }

  static void handleIndexInterrupt() {
    if (active_instance_ != nullptr) active_instance_->handleIndex();
  }

  float counts_per_turn_;
  int index_pin_;
  HardwareTimer timer_;
  volatile int32_t timer_overflows_ = 0;
  volatile int64_t count_offset_ = 0;
  volatile bool index_found_ = false;
  int64_t velocity_sample_count_ = 0;
  uint32_t velocity_sample_us_ = 0;
  uint32_t last_count_change_us_ = 0;
  float velocity_estimate_ = 0.0f;
  bool initialized_ = false;
  static Tim3EncoderSensor *active_instance_;
};

Tim3EncoderSensor *Tim3EncoderSensor::active_instance_ = nullptr;
Tim3EncoderSensor encoder(kEncoderCountsPerMotorTurn, kEncoderPinZ);

// Board schematic phase mapping:
// U = TIM1_CH1/CH1N, V = TIM1_CH2/CH2N, W = TIM1_CH3/CH3N.
BLDCDriver6PWM driver(PA8, PB13, PA9, PA12, PA10, PB15);
BLDCMotor motor(kMotorPolePairs);
// SimpleFOC's STM32G4 low-side backend uses one ADC injected sequence. PC3 and
// PB14 are both on ADC1, so measure U/W and reconstruct V = -(U + W).
LowsideCurrentSense current_sense(kPhaseShuntResistance,
                                  kCurrentSenseAmplifierGain,
                                  kCurrentSensePinU, _NC,
                                  kCurrentSensePinW);

OPAMP_HandleTypeDef opamp1 = {};
OPAMP_HandleTypeDef opamp2 = {};
OPAMP_HandleTypeDef opamp3 = {};

bool motor_running = false;
bool foc_aligned = false;
float output_zero_motor_angle = 0.0f;
float target_output_degrees = 0.0f;
float target_motor_angle = 0.0f;
float trajectory_motor_angle = 0.0f;
float trajectory_motor_velocity = 0.0f;
uint32_t position_profile_last_us = 0;
float target_test_current = 0.0f;
float target_test_velocity = 0.0f;

enum class TestMode : uint8_t { Position, Current, Velocity };
TestMode test_mode = TestMode::Position;

uint32_t foc_window_start_us = 0;
uint32_t foc_call_count = 0;
uint64_t foc_execution_sum_us = 0;
uint32_t foc_execution_max_us = 0;
float foc_frequency_hz = 0.0f;
float foc_execution_average_us = 0.0f;
uint32_t foc_execution_peak_us = 0;

bool initCurrentSenseOpamp(OPAMP_HandleTypeDef &opamp,
                           OPAMP_TypeDef *instance) {
  opamp.Instance = instance;
  opamp.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  opamp.Init.Mode = OPAMP_STANDALONE_MODE;
  opamp.Init.InvertingInput = OPAMP_INVERTINGINPUT_IO0;
  opamp.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  opamp.Init.InternalOutput = DISABLE;
  opamp.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  opamp.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;

  return HAL_OPAMP_Init(&opamp) == HAL_OK &&
         HAL_OPAMP_Start(&opamp) == HAL_OK;
}

bool initCurrentSenseFrontend() {
  // External OPAMP input and output pins must remain in analog mode. OPAMP
  // outputs are PA2/PA6/PB1 and are routed on the PCB to PC3/PC4/PB14.
  constexpr int analog_pins[] = {PA1, PA3, PA2, PA7, PA5, PA6,
                                 PB0, PB2, PB1, PC3, PC4, PB14};
  for (const int pin : analog_pins) {
    pinMode(pin, INPUT_ANALOG);
  }

  if (!initCurrentSenseOpamp(opamp1, OPAMP1) ||
      !initCurrentSenseOpamp(opamp2, OPAMP2) ||
      !initCurrentSenseOpamp(opamp3, OPAMP3)) {
    return false;
  }

  // Allow the three analog paths to settle before the first zero-current read.
  delay(5);
  return true;
}

void stopMotor() {
  motor_running = false;
  motor.disable();
  debug_serial.println("STOP: power stage disabled");
}

void startCurrentTest(float target_current) {
  if (!foc_aligned) {
    debug_serial.println("ALIGN first: send a");
    return;
  }
  if (fabsf(target_current) > kCurrentLimit) {
    debug_serial.println("ERROR: current exceeds configured limit");
    return;
  }

  target_test_current = target_current;
  motor.controller = MotionControlType::torque;
  test_mode = TestMode::Current;
  motor.enable();
  motor_running = true;
  debug_serial.print("CURRENT: target Iq = ");
  debug_serial.print(target_test_current, 4);
  debug_serial.println(" A");
}

void startVelocityTest(float target_velocity) {
  if (!foc_aligned) {
    debug_serial.println("ALIGN first: send a");
    return;
  }
  if (fabsf(target_velocity) > kVelocityTestLimit) {
    debug_serial.println("ERROR: velocity must be within -10 to +10 rad/s");
    return;
  }

  target_test_velocity = target_velocity;
  motor.controller = MotionControlType::velocity;
  test_mode = TestMode::Velocity;
  motor.enable();
  motor_running = true;
  debug_serial.print("VELOCITY: target motor velocity = ");
  debug_serial.print(target_test_velocity, 3);
  debug_serial.println(" rad/s");
}

void setOutputTarget(float output_degrees) {
  if (!foc_aligned) {
    debug_serial.println("ALIGN first: send a");
    return;
  }

  if (fabsf(output_degrees) > kMaximumOutputTargetDegrees) {
    debug_serial.println("ERROR: target must be within -360 to +360 degrees");
    return;
  }

  target_output_degrees = output_degrees;
  target_motor_angle = output_zero_motor_angle +
                       target_output_degrees / kRadiansToDegrees * kGearRatio;
  encoder.update();
  trajectory_motor_angle = encoder.getAngle();
  trajectory_motor_velocity = 0.0f;
  position_profile_last_us = micros();
  motor.PID_velocity.reset();
  motor.controller = MotionControlType::velocity;
  test_mode = TestMode::Position;
  motor.enable();
  motor_running = true;
  debug_serial.print("POSITION: target output = ");
  debug_serial.print(target_output_degrees, 3);
  debug_serial.println(" deg");
}

bool searchEncoderIndex() {
  if (!encoder.needsSearch()) {
    debug_serial.println("INDEX: already found");
    return true;
  }

  debug_serial.println("INDEX: application-level open-loop search");
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = kAlignmentVoltage;

  const uint32_t search_start_ms = millis();
  while (encoder.needsSearch() && millis() - search_start_ms < 10000U) {
    motor.loopFOC();
    motor.move(kIndexSearchVelocity);

    if (debug_serial.available() > 0) {
      const int command = debug_serial.read();
      if (command == 's' || command == 'S') {
        debug_serial.println("INDEX: aborted by user");
        break;
      }
    }
  }

  motor.disable();
  motor.controller = MotionControlType::angle;
  motor.voltage_limit = kClosedLoopVoltageLimit;

  if (encoder.needsSearch()) {
    debug_serial.println("ERROR: index not found");
    return false;
  }

  debug_serial.println("INDEX: found");
  return true;
}

void alignFoc() {
  if (motor_running) {
    debug_serial.println("STOP first, then align");
    return;
  }

  debug_serial.println("ALIGN: index search and electrical zero calibration");
  motor.enable();
  if (!searchEncoderIndex()) {
    motor.disable();
    return;
  }

  motor.enable();
  foc_aligned = motor.initFOC();
  motor.disable();

  if (!foc_aligned) {
    debug_serial.println("ERROR: FOC alignment failed");
    return;
  }

  encoder.update();
  output_zero_motor_angle = encoder.getAngle();
  target_output_degrees = 0.0f;
  target_motor_angle = output_zero_motor_angle;
  trajectory_motor_angle = output_zero_motor_angle;
  trajectory_motor_velocity = 0.0f;
  position_profile_last_us = micros();

  debug_serial.print("ALIGN OK, zero_electric_angle=");
  debug_serial.print(motor.zero_electric_angle, 6);
  debug_serial.print(", sensor_direction=");
  debug_serial.println(motor.sensor_direction == Direction::CW ? "CW" : "CCW");
}

void processCommand() {
  while (debug_serial.available() > 0) {
    switch (debug_serial.read()) {
      case 's':
      case 'S':
        stopMotor();
        break;
      case 'a':
      case 'A':
        alignFoc();
        break;
      case 'p':
      case 'P':
        setOutputTarget(debug_serial.parseFloat());
        break;
      case 'i':
      case 'I':
        startCurrentTest(debug_serial.parseFloat());
        break;
      case 'v':
      case 'V':
        startVelocityTest(debug_serial.parseFloat());
        break;
      case '\r':
      case '\n':
        break;
      default:
        debug_serial.println(
            "Commands: a=align, i <A>=Iq, v <rad/s>=velocity, "
            "p <deg>=position, s=stop");
        break;
    }
  }
}

}  // namespace

void setup() {
  led_init();

  debug_serial.begin(115200);
  debug_serial.setTimeout(100);
  SimpleFOCDebug::enable(&debug_serial);
  analogReadResolution(12);

  if (!initCurrentSenseFrontend()) {
    debug_serial.println("ERROR: OPAMP current-sense frontend init failed");
    while (true) {
      led_toggle(Led::Led3);
      delay(100);
    }
  }

  encoder.init();
  if (!encoder.initialized()) {
    debug_serial.println("ERROR: TIM3 hardware encoder init failed");
    while (true) {
      led_toggle(Led::Led3);
      delay(100);
    }
  }

  driver.voltage_power_supply = kBusVoltage;
  driver.voltage_limit = kDriverVoltageLimit;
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
  current_sense.linkDriver(&driver);
  if (!current_sense.init()) {
    debug_serial.println("ERROR: low-side current-sense init failed");
    driver.disable();
    while (true) {
      led_toggle(Led::Led3);
      delay(100);
    }
  }

  motor.linkSensor(&encoder);
  motor.linkCurrentSense(&current_sense);
  motor.controller = MotionControlType::angle;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.voltage_limit = kClosedLoopVoltageLimit;
  motor.current_limit = kCurrentLimit;
  motor.PID_current_q.P = kCurrentControllerP;
  motor.PID_current_q.I = kCurrentControllerI;
  motor.PID_current_q.D = 0.0f;
  motor.PID_current_q.output_ramp = 0.0f;
  motor.PID_current_d.P = kCurrentControllerP;
  motor.PID_current_d.I = kCurrentControllerI;
  motor.PID_current_d.D = 0.0f;
  motor.PID_current_d.output_ramp = 0.0f;
  motor.LPF_current_q.Tf = kCurrentFilterTf;
  motor.LPF_current_d.Tf = kCurrentFilterTf;
  motor.voltage_sensor_align = kFocAlignmentVoltage;
  motor.velocity_index_search = kIndexSearchVelocity;
  // Keep the unloaded high-speed response soft enough to avoid integral
  // wind-up and shorten the feedback delay compared with low-speed bring-up.
  motor.PID_velocity.P = 0.001f;
  motor.PID_velocity.I = 0.003f;
  motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.output_ramp = 0.5f;
  motor.LPF_velocity.Tf = 0.02f;
  motor.P_angle.P = 1.0f;
  motor.velocity_limit = kPositionVelocityLimit;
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

  debug_serial.println("Geared-output position control test");
  debug_serial.println(
      "Commands: a=align, i <A>=Iq, v <rad/s>=velocity, "
      "p <deg>=position, s=stop");
  debug_serial.println("Power stage is disabled; send a to align first.");
  debug_serial.println(
      "aligned,run,target_output_deg,actual_output_deg,error_deg,"
      "motor_rad_s,target_motor_rad_s,target_iq,uq,iq,id,motor_count,"
      "index_found");
  debug_serial.println("CUR,iu_a,iv_reconstructed_a,iw_a,sum_a");
}

void loop() {
  processCommand();

  if (motor_running) {
    const uint32_t foc_start_us = micros();
    motor.loopFOC();
    const uint32_t foc_duration_us = micros() - foc_start_us;
    foc_call_count++;
    foc_execution_sum_us += foc_duration_us;
    foc_execution_max_us = max(foc_execution_max_us, foc_duration_us);

    switch (test_mode) {
      case TestMode::Current:
        motor.move(target_test_current);
        break;
      case TestMode::Velocity:
        motor.move(target_test_velocity);
        break;
      case TestMode::Position:
        {
          const uint32_t profile_now_us = micros();
          const float profile_dt =
              (profile_now_us - position_profile_last_us) * 1e-6f;
          position_profile_last_us = profile_now_us;

          const float trajectory_remaining =
              target_motor_angle - trajectory_motor_angle;
          const float braking_velocity =
              sqrtf(2.0f * kPositionAccelerationLimit *
                    fabsf(trajectory_remaining));
          const float desired_velocity =
              _constrain(braking_velocity, 0.0f, kPositionVelocityLimit) *
              (trajectory_remaining >= 0.0f ? 1.0f : -1.0f);
          const float max_velocity_step =
              kPositionAccelerationLimit * profile_dt;
          trajectory_motor_velocity +=
              _constrain(desired_velocity - trajectory_motor_velocity,
                         -max_velocity_step, max_velocity_step);

          const float previous_remaining = trajectory_remaining;
          trajectory_motor_angle += trajectory_motor_velocity * profile_dt;
          const float new_remaining =
              target_motor_angle - trajectory_motor_angle;
          if (previous_remaining * new_remaining <= 0.0f) {
            trajectory_motor_angle = target_motor_angle;
            trajectory_motor_velocity = 0.0f;
          }

          const float position_correction =
              kPositionTrackingGain *
              (trajectory_motor_angle - motor.shaft_angle);
          const float velocity_command =
              _constrain(trajectory_motor_velocity + position_correction,
                         -kPositionVelocityLimit, kPositionVelocityLimit);
          motor.move(velocity_command);
        }
        break;
    }
  } else {
    encoder.update();
  }

  const uint32_t foc_now_us = micros();
  if (foc_window_start_us == 0) {
    foc_window_start_us = foc_now_us;
  }
  const uint32_t foc_window_us = foc_now_us - foc_window_start_us;
  if (foc_window_us >= 1000000U) {
    foc_frequency_hz = foc_call_count * 1000000.0f / foc_window_us;
    foc_execution_average_us =
        foc_call_count > 0
            ? static_cast<float>(foc_execution_sum_us) / foc_call_count
            : 0.0f;
    foc_execution_peak_us = foc_execution_max_us;
    foc_call_count = 0;
    foc_execution_sum_us = 0;
    foc_execution_max_us = 0;
    foc_window_start_us = foc_now_us;
  }

  static uint32_t last_report_ms = 0;
  const uint32_t now_ms = millis();
  if (now_ms - last_report_ms < kReportPeriodMs) {
    return;
  }
  last_report_ms = now_ms;

  const float motor_angle_rad = encoder.getAngle();
  const long motor_count =
      lroundf(motor_angle_rad * kEncoderCountsPerMotorTurn / _2PI);
  const float output_angle_deg =
      (motor_angle_rad - output_zero_motor_angle) * kRadiansToDegrees /
      kGearRatio;
  const float output_error_deg = target_output_degrees - output_angle_deg;

  debug_serial.print(foc_aligned ? 1 : 0);
  debug_serial.print(',');
  debug_serial.print(motor_running ? 1 : 0);
  debug_serial.print(',');
  debug_serial.print(target_output_degrees, 3);
  debug_serial.print(',');
  debug_serial.print(output_angle_deg, 3);
  debug_serial.print(',');
  debug_serial.print(output_error_deg, 3);
  debug_serial.print(',');
  debug_serial.print(motor.shaft_velocity, 3);
  debug_serial.print(',');
  debug_serial.print(motor.shaft_velocity_sp, 3);
  debug_serial.print(',');
  debug_serial.print(motor.current_sp, 4);
  debug_serial.print(',');
  debug_serial.print(motor.voltage.q, 3);
  debug_serial.print(',');
  debug_serial.print(motor.current.q, 4);
  debug_serial.print(',');
  debug_serial.print(motor.current.d, 4);
  debug_serial.print(',');
  debug_serial.print(motor_count);
  debug_serial.print(',');
  debug_serial.println(encoder.needsSearch() ? 0 : 1);

  debug_serial.print("FOC,");
  debug_serial.print(foc_frequency_hz, 1);
  debug_serial.print(',');
  debug_serial.print(foc_execution_average_us, 2);
  debug_serial.print(',');
  debug_serial.println(foc_execution_peak_us);

  const PhaseCurrent_s phase_current = current_sense.getPhaseCurrents();
  const float current_u = phase_current.a;
  const float current_w = phase_current.c;
  const float current_v = -(current_u + current_w);
  debug_serial.print("CUR,");
  debug_serial.print(current_u, 4);
  debug_serial.print(',');
  debug_serial.print(current_v, 4);
  debug_serial.print(',');
  debug_serial.print(current_w, 4);
  debug_serial.print(',');
  debug_serial.println(current_u + current_v + current_w, 4);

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
