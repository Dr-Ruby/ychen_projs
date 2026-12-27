#include <Arduino.h>
#include <Wire.h>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <freertos/semphr.h>

namespace {

constexpr gpio_num_t kPwmPins[] = {GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_4};  // D0, D1, D3
constexpr gpio_num_t kEnablePins[] = {GPIO_NUM_7, GPIO_NUM_8, GPIO_NUM_9};  // D8, D9, D10
constexpr gpio_num_t kBootButton = GPIO_NUM_0;
constexpr gpio_num_t kRunLed = GPIO_NUM_44;  // D7
constexpr int kSda = 5;  // D4
constexpr int kScl = 6;  // D5
constexpr uint32_t kEncoderClockHz = 100000;
constexpr uint32_t kClosedEncoderClockHz = 400000;
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint8_t kEncoderConfigRegister = 0x07;
constexpr uint8_t kStatusRegister = 0x0B;
constexpr uint8_t kRawAngleRegister = 0x0C;
constexpr uint8_t kGainRegister = 0x1A;
constexpr uint8_t kMagnitudeRegister = 0x1B;
constexpr uint8_t kMagnetDetected = 0x20;
constexpr uint8_t kMagnetTooWeak = 0x10;
constexpr uint8_t kMagnetTooStrong = 0x08;

constexpr ledc_mode_t kSpeedMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kPwmTimer = LEDC_TIMER_0;
constexpr uint32_t kDutyScale = 1024;
constexpr uint32_t kBenchHz = 1000;
constexpr uint32_t kMotorHz = 20000;
constexpr uint32_t kBootstrapMs = 4;
constexpr uint32_t kButtonHoldMs = 1200;
constexpr unsigned kMinSpinRpm = 30;
constexpr unsigned kMinClosedRpm = 1;
constexpr unsigned kMaxSpinRpm = 2000;
constexpr unsigned kMaxSpinSeconds = 30;
constexpr unsigned kMaxRawSpinSeconds = 15;
constexpr unsigned kMaxClosedSeconds = 15;
constexpr unsigned kMaxFixedHighSpeedSeconds = 35;
constexpr unsigned kFastSamplingThresholdRpm = 240;
constexpr uint32_t kEncoderSampleMs = 12;
constexpr uint32_t kFastEncoderSampleMs = 4;
// A 10 ms sample still covers less than half a turn at the measured speed cutoff.
constexpr uint32_t kMaxFastSampleIntervalMs = 10;

constexpr float kTwoPi = 6.283185307f;
constexpr float kPhaseOffset = kTwoPi / 3.0f;
constexpr float kPolePairs = 7.0f;
constexpr float kDutyAmplitude = 0.08f;
constexpr float kHighSpeedDutyBoost = 0.02f;
constexpr float kDutyBoostStartRpm = 260.0f;
constexpr float kDutyBoostFullRpm = 300.0f;
constexpr uint32_t kAlignMs = 450;
constexpr uint32_t kRampMs = 1800;
constexpr uint32_t kStallDelayMs = 2600;
// The motor tracked a 260 rpm command over the 1.8 s ramp in the bench test.
constexpr float kMaxTargetAcceleration = 145.0f;  // rpm per second
constexpr float kSlowRampStartRpm = 400.0f;
constexpr float kSlowRampEndRpm = 460.0f;
constexpr float kSlowRampAcceleration = 55.0f;  // rpm per second

constexpr uint32_t kClosedSampleUs = 1000;
constexpr uint32_t kMaxClosedSampleUs = 6500;
constexpr uint32_t kCommutationPeriodUs = 250;
constexpr uint32_t kMaxCommutationGapUs = 1500;
constexpr float kMaxCredibleEncoderRpm = 3000.0f;
constexpr float kEncoderCountsPerTurn = 4096.0f;
constexpr uint32_t kClosedSweepMs = 900;
constexpr uint32_t kClosedSettleMs = 350;
constexpr uint32_t kClosedCalibrationMs = kAlignMs + kClosedSweepMs + kClosedSettleMs;
constexpr float kClosedAcceleration = 170.0f;  // rpm per second
constexpr float kClosedFeedforward = 0.00020f;  // duty amplitude per rpm
constexpr float kClosedKp = 0.00035f;  // duty amplitude per rpm
constexpr float kClosedKi = 0.0010f;  // duty amplitude per rpm-second
constexpr float kClosedMaxAmplitude = 0.12f;
constexpr float kCreepAcceleration = 45.0f;  // rpm per second
constexpr float kCreepAngleGain = 2.8f;  // duty amplitude per mechanical turn
constexpr float kCreepSpeedDamping = 0.00065f;  // duty amplitude per rpm
constexpr float kCreepAmplitudeLimit = 0.08f;
constexpr float kCreepSpeedFilterMs = 180.0f;
constexpr int kCreepMotionCounts = 8;
constexpr uint32_t kCreepStallMs = 2100;
constexpr uint32_t kHostGuardTimeoutMs = 550;
constexpr unsigned kMaxTuningRpm = 1000;
constexpr unsigned kHighSpeedTuningTargetRpm = 730;
constexpr float kTuningRampKneeRpm = 620.0f;
constexpr float kTuningHighAcceleration = 55.0f;  // rpm per second above the knee
constexpr float kTuningBlendStartRpm = 400.0f;
constexpr float kTuningHighKp = 0.00018f;
constexpr float kTuningHighKi = 0.00045f;
constexpr float kTuningAmplitudeRise = 0.065f;  // duty amplitude per second
constexpr int kDefaultTuningPhaseLeadUs = 450;
constexpr int kMinTuningPhaseLeadUs = 150;
constexpr int kMinFixedPhaseLeadUs = -100;
constexpr int kMaxTuningPhaseLeadUs = 1300;
constexpr unsigned kMinTuningPercent = 12;
constexpr unsigned kMaxTuningPercent = 25;
// A 42% sine amplitude leaves the commanded phase duties between 8% and 92%.
constexpr unsigned kMaxFixedHighSpeedPercent = 42;
constexpr unsigned kMaxHeadroomCommandPercent = 43;
constexpr float kMaxPhaseDutySwing = kMaxFixedHighSpeedPercent * 0.01f;
constexpr float kTuningAmplitudePerRpm = 0.00016f;
constexpr unsigned kMinHeadroomTargetRpm = 1850;
constexpr float kHeadroomStartRpm = 1550.0f;
constexpr float kTopHeadroomStartRpm = 1900.0f;
constexpr float kHeadroomAmplitudePerRpm = 0.00010f;
constexpr float kMaxHeadroomAmplitude = 0.015f;
constexpr float kSmoothCommutationStartRpm = 900.0f;
constexpr float kAngleCorrectionTimeUs = 12000.0f;
constexpr float kMaxAngleCorrectionTurnsPerUs = 90.0f / 60.0e6f;
constexpr float kMaxTrackedAngleErrorTurns = 0.030f;

enum class Mode : uint8_t { Idle, Bench, Spin, SpinRaw, Closed };
enum class EncoderState : uint8_t { Unavailable, MagnetFault, WeakMagnet, Ready };

struct DriveSettings {
  uint32_t durationMs;
  unsigned targetRpm;
  float tuningAmplitude = 0.0f;
  int phaseLeadUs = kDefaultTuningPhaseLeadUs;
  bool fixedCommutation = false;
  bool allowHeadroom = false;
  bool hostGuarded = false;
  bool smoothCommutation = false;
};

constexpr DriveSettings kBenchSettings{15000, 0};
constexpr DriveSettings kSpinDefaults{6500, 120};
constexpr DriveSettings kRawSpinDefaults{3000, 60};
constexpr DriveSettings kClosedDefaults{6000, 100};

struct ClosedLoopState {
  uint8_t previousEncoderConfig[2]{};
  bool restoreEncoderConfig = false;
  uint16_t sweepStart = 0;
  uint16_t electricalZero = 0;
  int direction = 0;
  float referenceRpm = 0.0f;
  float integral = 0.0f;
  float amplitude = 0.0f;
  float amplitudeLimit = 0.0f;
  uint32_t longestSampleUs = 0;
  int64_t creepCounts = 0;
  int64_t lastMotionCounts = 0;
  uint32_t trackedSampleUs = 0;
  float trackedTurns = 0.0f;
  float trackedRate = 0.0f;
  bool angleTrackerActive = false;
};

struct CommutationField {
  uint32_t sampleTimeUs;
  float rotorTurns;
  float turnsPerUs;
  float leadUs;
  float amplitude;
};

struct CommutationStats {
  uint32_t updates;
  uint32_t firstUpdateUs;
  uint32_t lastUpdateUs;
  uint32_t longestGapUs;

  float meanPeriodUs() const {
    return updates > 1 ? float(lastUpdateUs - firstUpdateUs) / (updates - 1) : 0.0f;
  }
};

struct FixedCommutationState {
  esp_timer_handle_t timer = nullptr;
  SemaphoreHandle_t mutex = nullptr;
  bool running = false;  // Accessed only by the Arduino task.
  // The mutex guards the snapshot and PWM writes while the timer is running.
  bool enabled = false;
  CommutationField field{};
  CommutationStats stats{};
  std::atomic<const char*> fault{nullptr};
};

Mode mode = Mode::Idle;
DriveSettings activeDrive{};
EncoderState encoderState = EncoderState::Unavailable;
uint8_t encoderStatus = 0;
bool pwmReady = false;
bool i2cReady = false;
bool driveStarted = false;
bool haveAngle = false;
bool ledOn = false;
unsigned benchPhase = 0;
uint16_t angleRaw = 0;
float rpm = 0.0f;
uint32_t sampleAtMs = 0;
uint32_t sampleAtUs = 0;
uint32_t motionAtMs = 0;
uint32_t ledMotionAtMs = 0;
bool ledMotionPending = false;
uint32_t runAtMs = 0;
int64_t runAtUs = 0;
uint32_t hostGuardAtMs = 0;
uint32_t motorUpdateAtUs = 0;
float theta = 0.0f;
ClosedLoopState closedLoop;
FixedCommutationState commutation;
const char* lastStop = "startup";
esp_timer_handle_t cutoff = nullptr;
std::atomic_bool cutoffExpired{false};

bool buttonRaw = false;
bool buttonStable = false;
bool buttonCanStart = false;
uint32_t buttonChangedMs = 0;
uint32_t buttonPressedMs = 0;

char command[64];
size_t commandLength = 0;
bool commandTooLong = false;

void setEnablesLow() {
  for (gpio_num_t pin : kEnablePins) {
    gpio_set_level(pin, 0);
  }
}

void onCutoff(void*) {
  setEnablesLow();
  gpio_set_level(kRunLed, 0);
  cutoffExpired.store(true);
}

bool setDuty(unsigned phase, uint32_t duty) {
  const auto channel = static_cast<ledc_channel_t>(phase);
  return ledc_set_duty(kSpeedMode, channel, duty) == ESP_OK &&
         ledc_update_duty(kSpeedMode, channel) == ESP_OK;
}

bool setDuties(uint32_t u, uint32_t v, uint32_t w) {
  const bool okU = setDuty(0, u);
  const bool okV = setDuty(1, v);
  const bool okW = setDuty(2, w);
  return okU && okV && okW;
}

uint32_t centeredDuty(float phaseVoltage) {
  return static_cast<uint32_t>(lroundf((0.5f + phaseVoltage) * kDutyScale));
}

bool setMotorField(float angle, float amplitude) {
  const float u = amplitude * sinf(angle);
  const float v = amplitude * sinf(angle - kPhaseOffset);
  const float w = amplitude * sinf(angle + kPhaseOffset);
  float commonMode = 0.0f;
  if (amplitude > kMaxPhaseDutySwing) {
    // Shift all three duties equally to keep them in range without changing line-to-line voltage.
    const float minimum = fminf(u, fminf(v, w));
    const float maximum = fmaxf(u, fmaxf(v, w));
    commonMode = fminf(fmaxf(0.0f, -kMaxPhaseDutySwing - minimum), kMaxPhaseDutySwing - maximum);
  }
  return setDuties(centeredDuty(u + commonMode), centeredDuty(v + commonMode), centeredDuty(w + commonMode));
}

void onCommutation(void*) {
  if (xSemaphoreTake(commutation.mutex, 0) != pdTRUE) {
    return;
  }
  if (commutation.enabled && !cutoffExpired.load()) {
    const uint32_t nowUs = micros();
    const auto& field = commutation.field;
    auto& stats = commutation.stats;
    const uint32_t ageUs = nowUs - field.sampleTimeUs;
    const uint32_t gapUs = stats.updates == 0 ? kCommutationPeriodUs : nowUs - stats.lastUpdateUs;
    if (gapUs > stats.longestGapUs) {
      stats.longestGapUs = gapUs;
    }
    const char* reason = nullptr;
    if (ageUs > kMaxClosedSampleUs) {
      reason = "fixed commutation encoder sample stale";
    } else if (gapUs > kMaxCommutationGapUs) {
      reason = "fixed commutation timer delayed";
    } else if (gapUs >= kCommutationPeriodUs / 2) {
      // A late timer callback can be followed by a catch-up callback. Coalesce such updates.
      const float turns = field.rotorTurns + field.turnsPerUs * (ageUs + field.leadUs);
      const float angle = kTwoPi * (kPolePairs * turns + 0.25f);
      if (setMotorField(angle, field.amplitude)) {
        if (stats.updates++ == 0) {
          stats.firstUpdateUs = nowUs;
        }
        stats.lastUpdateUs = nowUs;
      } else {
        reason = "fixed commutation PWM update fault";
      }
    }
    if (reason != nullptr) {
      setEnablesLow();
      gpio_set_level(kRunLed, 0);
      commutation.enabled = false;
      commutation.fault.store(reason);
    }
  }
  xSemaphoreGive(commutation.mutex);
}

bool startCommutation(const CommutationField& field) {
  if (commutation.timer == nullptr) {
    return false;
  }
  xSemaphoreTake(commutation.mutex, portMAX_DELAY);
  commutation.field = field;
  commutation.stats = {};
  commutation.enabled = true;
  xSemaphoreGive(commutation.mutex);
  commutation.running = esp_timer_start_periodic(commutation.timer, kCommutationPeriodUs) == ESP_OK;
  if (!commutation.running) {
    xSemaphoreTake(commutation.mutex, portMAX_DELAY);
    commutation.enabled = false;
    xSemaphoreGive(commutation.mutex);
  }
  return commutation.running;
}

CommutationStats stopCommutation() {
  esp_timer_stop(commutation.timer);
  xSemaphoreTake(commutation.mutex, portMAX_DELAY);
  commutation.enabled = false;
  const auto stats = commutation.stats;
  xSemaphoreGive(commutation.mutex);
  commutation.running = false;
  return stats;
}

bool writeEncoderConfig(const uint8_t* config) {
  Wire.beginTransmission(kAs5600Address);
  Wire.write(kEncoderConfigRegister);
  Wire.write(config, 2);
  return Wire.endTransmission() == 0;
}

void stopDrive(const char* reason) {
  setEnablesLow();
  gpio_set_level(kRunLed, 0);
  ledOn = false;
  ledMotionPending = false;
  if (cutoff != nullptr) {
    esp_timer_stop(cutoff);
  }
  const bool fixedWasRunning = commutation.running;
  const auto commutationStats = fixedWasRunning ? stopCommutation() : CommutationStats{};
  commutation.fault.store(nullptr);
  if (pwmReady && !setDuties(0, 0, 0)) {
    pwmReady = false;
  }
  mode = Mode::Idle;
  driveStarted = false;
  lastStop = reason;
  if (fixedWasRunning) {
    Serial.printf("OK fixed commutation updates=%lu mean_us=%.1f max_gap_us=%lu\n",
                  static_cast<unsigned long>(commutationStats.updates), commutationStats.meanPeriodUs(),
                  static_cast<unsigned long>(commutationStats.longestGapUs));
  }
  if (closedLoop.restoreEncoderConfig) {
    closedLoop.restoreEncoderConfig = false;
    Wire.setClock(kEncoderClockHz);
    if (!writeEncoderConfig(closedLoop.previousEncoderConfig)) {
      Serial.println("WARN could not restore AS5600 filter configuration");
    }
  }
}

bool setupPwm() {
  ledc_timer_config_t timer{};
  timer.speed_mode = kSpeedMode;
  timer.duty_resolution = LEDC_TIMER_10_BIT;
  timer.timer_num = kPwmTimer;
  timer.freq_hz = kBenchHz;
  timer.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer) != ESP_OK) {
    return false;
  }

  for (unsigned i = 0; i < 3; ++i) {
    ledc_channel_config_t channel{};
    channel.gpio_num = kPwmPins[i];
    channel.speed_mode = kSpeedMode;
    channel.channel = static_cast<ledc_channel_t>(i);
    channel.timer_sel = kPwmTimer;
    if (ledc_channel_config(&channel) != ESP_OK) {
      return false;
    }
  }
  return true;
}

bool readEncoderRegisters(uint8_t reg, uint8_t* bytes, size_t count) {
  if (!i2cReady) {
    return false;
  }
  Wire.beginTransmission(kAs5600Address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kAs5600Address, count, true) != count) {
    return false;
  }
  for (size_t index = 0; index < count; ++index) {
    bytes[index] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

uint16_t encoderRegisterValue(const uint8_t* bytes) {
  return static_cast<uint16_t>((bytes[0] & 0x0F) << 8) | bytes[1];
}

EncoderState readEncoder(uint16_t& angle) {
  uint8_t values[3];
  if (!readEncoderRegisters(kStatusRegister, values, sizeof(values))) {
    return EncoderState::Unavailable;
  }

  encoderStatus = values[0];
  angle = encoderRegisterValue(values + 1);
  if (!(encoderStatus & kMagnetDetected) || (encoderStatus & kMagnetTooStrong)) {
    return EncoderState::MagnetFault;
  }
  return encoderStatus & kMagnetTooWeak ? EncoderState::WeakMagnet : EncoderState::Ready;
}

const char* encoderName(EncoderState state) {
  if (state == EncoderState::Ready) {
    return "ok";
  }
  return state == EncoderState::Unavailable ? "unavailable" : "magnet_fault";
}

bool encoderUsableForSpin(Mode requested) {
  return encoderState == EncoderState::Ready ||
         ((requested == Mode::SpinRaw || requested == Mode::Closed) &&
          encoderState == EncoderState::WeakMagnet);
}

int encoderDelta(uint16_t current, uint16_t previous) {
  const int delta = static_cast<int>(current) - static_cast<int>(previous);
  if (delta > 2048) {
    return delta - 4096;
  }
  return delta < -2048 ? delta + 4096 : delta;
}

void sampleEncoder(uint32_t now) {
  const bool closed = mode == Mode::Closed;
  const bool creep = closed && activeDrive.targetRpm < kMinSpinRpm && closedLoop.direction != 0;
  const bool fastSampling = (mode == Mode::Spin || mode == Mode::SpinRaw) &&
                            activeDrive.targetRpm > kFastSamplingThresholdRpm;
  const uint32_t samplePeriod = fastSampling ? kFastEncoderSampleMs : kEncoderSampleMs;
  const uint32_t elapsed = now - sampleAtMs;
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - sampleAtUs;
  if (closed ? elapsedUs < kClosedSampleUs : elapsed < samplePeriod) {
    return;
  }
  sampleAtMs = now;
  sampleAtUs = nowUs;
  if (closed && elapsedUs > closedLoop.longestSampleUs) {
    closedLoop.longestSampleUs = elapsedUs;
  }
  if ((closed && elapsedUs > kMaxClosedSampleUs) || (fastSampling && elapsed > kMaxFastSampleIntervalMs)) {
    haveAngle = false;
    rpm = 0.0f;
    stopDrive("encoder sample delayed");
    return;
  }

  uint16_t reading = 0;
  encoderState = readEncoder(reading);
  if (encoderState != EncoderState::Ready && encoderState != EncoderState::WeakMagnet) {
    haveAngle = false;
    rpm = 0.0f;
    return;
  }

  if (haveAngle) {
    const float intervalMs = closed ? elapsedUs * 0.001f : static_cast<float>(elapsed);
    const int counts = encoderDelta(reading, angleRaw);
    const float instantRpm = counts * (60000.0f / kEncoderCountsPerTurn) / intervalMs;
    if (closed && fabsf(instantRpm) > kMaxCredibleEncoderRpm) {
      haveAngle = false;
      rpm = 0.0f;
      stopDrive("encoder angle jump");
      return;
    }
    const float filterMs = creep ? kCreepSpeedFilterMs : 20.0f;
    const float blend = closed ? intervalMs / (filterMs + intervalMs) : 0.18f;
    rpm += blend * (instantRpm - rpm);
    if (creep) {
      closedLoop.creepCounts += closedLoop.direction * counts;
    }
  }
  angleRaw = reading;
  haveAngle = true;
  const float motionRpm = closed ? closedLoop.direction * rpm : fabsf(rpm);
  if (creep && closedLoop.creepCounts - closedLoop.lastMotionCounts >= kCreepMotionCounts) {
    closedLoop.lastMotionCounts = closedLoop.creepCounts;
    motionAtMs = now;
  } else if (!creep && motionRpm >= 18.0f) {
    motionAtMs = now;
  }
}

bool setupClosedEncoder() {
  if (!readEncoderRegisters(kEncoderConfigRegister, closedLoop.previousEncoderConfig, 2)) {
    return false;
  }
  // Select the 2x slow filter and normal power mode in the volatile CONF register.
  const uint8_t fastConfig[] = {
      static_cast<uint8_t>(closedLoop.previousEncoderConfig[0] | 0x03),
      static_cast<uint8_t>(closedLoop.previousEncoderConfig[1] & ~0x03),
  };
  closedLoop.restoreEncoderConfig = true;
  if (!writeEncoderConfig(fastConfig) || !Wire.setClock(kClosedEncoderClockHz)) {
    return false;
  }
  uint8_t readback[2];
  return readEncoderRegisters(kEncoderConfigRegister, readback, 2) &&
         readback[0] == fastConfig[0] && readback[1] == fastConfig[1];
}

bool startDrive(Mode requested, unsigned phase, DriveSettings settings) {
  if (mode != Mode::Idle || !pwmReady || cutoff == nullptr ||
      (settings.fixedCommutation && commutation.timer == nullptr)) {
    return false;
  }
  const bool closed = requested == Mode::Closed;
  const bool motorTest = requested == Mode::Spin || requested == Mode::SpinRaw || closed;
  if (motorTest) {
    uint16_t reading = 0;
    encoderState = readEncoder(reading);
    if (!encoderUsableForSpin(requested) || fabsf(rpm) > 30.0f ||
        ((requested == Mode::SpinRaw || closed) && !haveAngle)) {
      return false;
    }
  }

  setEnablesLow();
  const uint32_t frequency = requested == Mode::Bench ? kBenchHz : kMotorHz;
  if (ledc_set_freq(kSpeedMode, kPwmTimer, frequency) != ESP_OK ||
      !setDuties(0, 0, 0)) {
    stopDrive("PWM configuration fault");
    return false;
  }

  if (closed) {
    closedLoop = {};
    if (!setupClosedEncoder()) {
      stopDrive("encoder configuration fault");
      return false;
    }
  }

  cutoffExpired.store(false);
  const uint32_t cutoffMs = settings.durationMs == 0 ? kHostGuardTimeoutMs : settings.durationMs;
  if (esp_timer_start_once(cutoff, static_cast<uint64_t>(cutoffMs) * 1000) != ESP_OK) {
    stopDrive("cutoff timer fault");
    return false;
  }

  mode = requested;
  activeDrive = settings;
  benchPhase = phase;
  runAtMs = millis();
  runAtUs = esp_timer_get_time();
  hostGuardAtMs = runAtMs;
  if (closed || (motorTest && settings.targetRpm > kFastSamplingThresholdRpm)) {
    // Start the faster sampling clock from the stationary check above.
    sampleAtMs = runAtMs;
    sampleAtUs = micros();
    haveAngle = false;
    rpm = 0.0f;
  }
  motionAtMs = runAtMs;
  theta = 0.0f;
  motorUpdateAtUs = micros();
  driveStarted = false;

  // A low PWM input turns on the low-side MOSFET and charges the bootstrap.
  for (unsigned i = 0; i < 3; ++i) {
    gpio_set_level(kEnablePins[i], motorTest || i == phase);
  }
  return true;
}

void updateRunLed(uint32_t now) {
  const bool creep = mode == Mode::Closed && activeDrive.targetRpm < kMinSpinRpm;
  const float threshold = creep ? activeDrive.targetRpm * (ledOn ? 0.25f : 0.5f) : (ledOn ? 15.0f : 25.0f);
  const bool motion = fabsf(rpm) >= threshold;
  if (!motion) {
    ledMotionPending = false;
    ledOn = false;
  } else if (!ledMotionPending) {
    ledMotionPending = true;
    ledMotionAtMs = now;
  } else if (now - ledMotionAtMs >= 220) {
    ledOn = true;
  }
  gpio_set_level(kRunLed, ledOn);
}

void serviceCreep(uint32_t now, double trackingSeconds, float measuredRpm, uint32_t nowUs) {
  if (now - motionAtMs >= kCreepStallMs) {
    stopDrive("low-speed shaft motion not detected");
    return;
  }
  const float target = static_cast<float>(activeDrive.targetRpm);
  if (trackingSeconds > 0.25f && (measuredRpm < -5.0f || measuredRpm > fmaxf(10.0f, 1.6f * target))) {
    stopDrive("low-speed tracking fault");
    return;
  }
  const double rampSeconds = fmin(trackingSeconds, target / kCreepAcceleration);
  closedLoop.referenceRpm = kCreepAcceleration * rampSeconds;
  const double referenceTurns = (0.5 * closedLoop.referenceRpm * rampSeconds +
                                 target * (trackingSeconds - rampSeconds)) / 60.0;
  const double measuredTurns = closedLoop.creepCounts / static_cast<double>(kEncoderCountsPerTurn);
  const float demand = kCreepAngleGain * static_cast<float>(referenceTurns - measuredTurns) +
                       kCreepSpeedDamping * (closedLoop.referenceRpm - measuredRpm);
  closedLoop.amplitudeLimit = kCreepAmplitudeLimit;
  closedLoop.amplitude = fminf(fmaxf(demand, -kCreepAmplitudeLimit), kCreepAmplitudeLimit);
  const float travel = measuredRpm / 60.0f * (nowUs - sampleAtUs) * 1e-6f;
  const float rotorTurns = closedLoop.direction * encoderDelta(angleRaw, closedLoop.electricalZero) / kEncoderCountsPerTurn;
  const float angle = kTwoPi * (kPolePairs * (rotorTurns + travel) + 0.25f);
  if (!setMotorField(angle, closedLoop.amplitude)) {
    stopDrive("PWM update fault");
    return;
  }
  updateRunLed(now);
}

bool trackCommutationAngle(CommutationField& field, float measuredRpm) {
  if (!closedLoop.angleTrackerActive) {
    if (measuredRpm < kSmoothCommutationStartRpm) return true;
    closedLoop.angleTrackerActive = true;
    closedLoop.trackedSampleUs = field.sampleTimeUs;
    closedLoop.trackedTurns = field.rotorTurns;
    closedLoop.trackedRate = field.turnsPerUs;
  } else if (field.sampleTimeUs != closedLoop.trackedSampleUs) {
    const uint32_t sampleGapUs = field.sampleTimeUs - closedLoop.trackedSampleUs;
    const float prediction = closedLoop.trackedTurns + closedLoop.trackedRate * sampleGapUs;
    const float residual = field.rotorTurns - prediction;
    const float errorTurns = residual - roundf(residual);
    if (fabsf(errorTurns) > kMaxTrackedAngleErrorTurns) return false;

    // Update velocity to close the angle error over several samples without stepping the field.
    const float correction = fminf(fmaxf(errorTurns / kAngleCorrectionTimeUs, -kMaxAngleCorrectionTurnsPerUs),
                                   kMaxAngleCorrectionTurnsPerUs);
    closedLoop.trackedTurns = prediction - roundf(prediction);
    closedLoop.trackedRate = field.turnsPerUs + correction;
    closedLoop.trackedSampleUs = field.sampleTimeUs;
  }
  field.rotorTurns = closedLoop.trackedTurns;
  field.turnsPerUs = closedLoop.trackedRate;
  return true;
}

void serviceClosedLoop(uint32_t now, uint64_t elapsed, uint32_t stepUs, uint32_t nowUs) {
  if (elapsed < kClosedCalibrationMs) {
    if (elapsed < kAlignMs) {
      closedLoop.sweepStart = angleRaw;
    }
    const float sweep = elapsed < kAlignMs ? 0.0f : fminf((elapsed - kAlignMs) / float(kClosedSweepMs), 1.0f);
    const float alignmentAmplitude = kDutyAmplitude * fminf(elapsed / 220.0f, 1.0f);
    if (!setMotorField(kTwoPi * sweep, alignmentAmplitude)) {
      stopDrive("PWM update fault");
    }
    return;
  }

  if (closedLoop.direction == 0) {
    const int travel = encoderDelta(angleRaw, closedLoop.sweepStart);
    const float expectedCounts = kEncoderCountsPerTurn / kPolePairs;
    if (fabsf(fabsf(travel) - expectedCounts) > 0.30f * expectedCounts || fabsf(rpm) > 25.0f) {
      stopDrive("rotor alignment failed");
      Serial.printf("ERR closed alignment travel=%d counts rpm=%.1f\n", travel, rpm);
      return;
    }
    closedLoop.direction = travel > 0 ? 1 : -1;
    closedLoop.electricalZero = angleRaw;
    motionAtMs = now;
    if (activeDrive.targetRpm < kMinSpinRpm) {
      rpm = 0.0f;
    }
    Serial.printf("OK closed alignment direction=%d zero=%u travel=%d counts\n",
                  closedLoop.direction, static_cast<unsigned>(angleRaw), travel);
  }

  const uint64_t trackingMs = elapsed - kClosedCalibrationMs;
  const float measuredRpm = closedLoop.direction * rpm;
  if (activeDrive.targetRpm < kMinSpinRpm) {
    serviceCreep(now, trackingMs * 0.001, measuredRpm, nowUs);
    return;
  }
  if (trackingMs > 125 && measuredRpm < -55.0f) {
    stopDrive("unexpected reverse rotation");
    return;
  }
  if (now - motionAtMs >= 650) {
    stopDrive("closed-loop shaft motion not detected");
    return;
  }

  const bool highSpeedTuning = activeDrive.tuningAmplitude > 0.0f &&
                               activeDrive.targetRpm > kHighSpeedTuningTargetRpm;
  const float trackingSeconds = trackingMs * 0.001f;
  float rampRpm = kClosedAcceleration * trackingSeconds;
  float tuningBlend = 0.0f;
  if (highSpeedTuning) {
    const float secondsAboveKnee = fmaxf(trackingSeconds - kTuningRampKneeRpm / kClosedAcceleration, 0.0f);
    rampRpm -= (kClosedAcceleration - kTuningHighAcceleration) * secondsAboveKnee;
    tuningBlend = fminf(fmaxf((measuredRpm - kTuningBlendStartRpm) /
                             (kTuningRampKneeRpm - kTuningBlendStartRpm), 0.0f), 1.0f);
  }
  closedLoop.referenceRpm = fminf(activeDrive.targetRpm, rampRpm);
  const float error = closedLoop.referenceRpm - measuredRpm;
  const float kp = kClosedKp + tuningBlend * (kTuningHighKp - kClosedKp);
  const float ki = kClosedKi + tuningBlend * (kTuningHighKi - kClosedKi);
  const float feedforwardAndP = kClosedFeedforward * closedLoop.referenceRpm + kp * error;
  const float lowSpeedLimit = kDutyAmplitude + kHighSpeedDutyBoost;
  float amplitudeLimit = activeDrive.targetRpm <= 400 ? lowSpeedLimit : kClosedMaxAmplitude;
  if (activeDrive.tuningAmplitude > 0.0f) {
    // Keep the existing startup limit. Only measured forward speed unlocks higher voltage.
    float speedLimit = lowSpeedLimit + kTuningAmplitudePerRpm * fmaxf(measuredRpm, 0.0f);
    if (activeDrive.allowHeadroom) {
      // Make up some of the voltage lost when the measured speed lags the ramp.
      const float available = kHeadroomAmplitudePerRpm * fmaxf(measuredRpm - kHeadroomStartRpm, 0.0f);
      const float requested = kTuningAmplitudePerRpm * fmaxf(error, 0.0f);
      speedLimit += fminf(requested, fminf(available, kMaxHeadroomAmplitude));
      const float topSpeedAllowance = kHeadroomAmplitudePerRpm * fmaxf(measuredRpm - kTopHeadroomStartRpm, 0.0f);
      const float extendedCommand = fmaxf(activeDrive.tuningAmplitude - kMaxPhaseDutySwing, 0.0f);
      speedLimit += fminf(topSpeedAllowance, extendedCommand);
    }
    amplitudeLimit = fminf(activeDrive.tuningAmplitude, speedLimit);
  }
  closedLoop.amplitudeLimit = amplitudeLimit;
  const float stepSeconds = stepUs * 1e-6f;
  float allowedAmplitude = amplitudeLimit;
  if (highSpeedTuning) {
    // Allow immediate reductions and prevent the integrator from winding up during the rising slew limit.
    allowedAmplitude = fminf(amplitudeLimit, closedLoop.amplitude + kTuningAmplitudeRise * stepSeconds);
  }
  const float nextIntegral = closedLoop.integral + ki * error * stepSeconds;
  const float nextAmplitude = feedforwardAndP + nextIntegral;
  if ((nextAmplitude > 0.0f || error > 0.0f) && (nextAmplitude < allowedAmplitude || error < 0.0f)) {
    closedLoop.integral = fminf(fmaxf(nextIntegral, -amplitudeLimit), amplitudeLimit);
  }
  closedLoop.amplitude = fminf(fmaxf(feedforwardAndP + closedLoop.integral, 0.0f), allowedAmplitude);

  // Predict rotor angle at the PWM update. The tuning lead compensates for sensor filtering and held duty.
  const float rotorTurns = closedLoop.direction * encoderDelta(angleRaw, closedLoop.electricalZero) / kEncoderCountsPerTurn;
  if (activeDrive.fixedCommutation) {
    CommutationField field{sampleAtUs, rotorTurns, measuredRpm / 60.0f * 1e-6f,
                           tuningBlend * activeDrive.phaseLeadUs, closedLoop.amplitude};
    if (activeDrive.smoothCommutation && !trackCommutationAngle(field, measuredRpm)) {
      stopDrive("commutation angle tracking error");
      return;
    }
    if (commutation.running) {
      xSemaphoreTake(commutation.mutex, portMAX_DELAY);
      commutation.field = field;
      xSemaphoreGive(commutation.mutex);
    } else if (!startCommutation(field)) {
      stopDrive("fixed commutation timer fault");
      return;
    }
    updateRunLed(now);
    return;
  }
  const float predictionUs = (nowUs - sampleAtUs) + tuningBlend * activeDrive.phaseLeadUs;
  const float estimatedTravel = (measuredRpm / 60.0f) * predictionUs * 1e-6f;
  const float fieldAngle = kTwoPi * (kPolePairs * (rotorTurns + estimatedTravel) + 0.25f);
  if (!setMotorField(fieldAngle, closedLoop.amplitude)) {
    stopDrive("PWM update fault");
    return;
  }
  updateRunLed(now);
}

void serviceDrive(uint32_t now) {
  if (cutoffExpired.exchange(false)) {
    stopDrive(activeDrive.durationMs == 0 ? "current monitor heartbeat lost" : "test timer expired");
  }
  if (const char* fault = commutation.fault.exchange(nullptr)) {
    stopDrive(fault);
  }
  if (mode == Mode::Idle) {
    return;
  }
  if (activeDrive.hostGuarded && now - hostGuardAtMs >= kHostGuardTimeoutMs) {
    stopDrive("current monitor heartbeat lost");
    return;
  }

  const uint64_t elapsed = activeDrive.durationMs == 0
      ? static_cast<uint64_t>(esp_timer_get_time() - runAtUs) / 1000
      : now - runAtMs;
  if (activeDrive.durationMs != 0 && elapsed >= activeDrive.durationMs) {
    stopDrive("test timer expired");
    return;
  }
  if (elapsed < kBootstrapMs) {
    return;
  }

  if (mode == Mode::Bench) {
    if (!driveStarted) {
      driveStarted = setDuty(benchPhase, kDutyScale / 2);
      if (!driveStarted) {
        stopDrive("PWM update fault");
      }
    }
    return;
  }

  const bool closed = mode == Mode::Closed;
  if (!encoderUsableForSpin(mode) || (closed && !haveAngle)) {
    stopDrive("encoder fault");
    return;
  }
  if (!closed && elapsed >= kStallDelayMs && now - motionAtMs >= 650) {
    stopDrive("shaft motion not detected");
    return;
  }
  const float overspeedRpm = closed ? fmaxf(150.0f, 1.15f * activeDrive.targetRpm)
                                    : fmaxf(350.0f, 1.10f * activeDrive.targetRpm);
  if (fabsf(rpm) > overspeedRpm) {
    stopDrive("overspeed");
    return;
  }

  const uint32_t nowUs = micros();
  const uint32_t stepUs = nowUs - motorUpdateAtUs;
  if (stepUs < 1000) {
    return;
  }
  motorUpdateAtUs = nowUs;

  if (closed) {
    serviceClosedLoop(now, elapsed, stepUs, nowUs);
    return;
  }

  const float rampSeconds = elapsed > kAlignMs ? (elapsed - kAlignMs) * 0.001f : 0.0f;
  const float rampRate = fminf(kMaxTargetAcceleration, 1000.0f * activeDrive.targetRpm / kRampMs);
  const float slowRampDuration = (kSlowRampEndRpm - kSlowRampStartRpm) / kSlowRampAcceleration;
  const float slowRampElapsed = fminf(fmaxf(rampSeconds - kSlowRampStartRpm / rampRate, 0.0f), slowRampDuration);
  // Subtract only the speed that the nominal ramp would have gained in the slower interval.
  const float rampRpm = fminf(activeDrive.targetRpm,
                            rampRate * rampSeconds - (rampRate - kSlowRampAcceleration) * slowRampElapsed);
  const float boostFraction = (rampRpm - kDutyBoostStartRpm) / (kDutyBoostFullRpm - kDutyBoostStartRpm);
  const float dutyBoost = kHighSpeedDutyBoost * fminf(fmaxf(boostFraction, 0.0f), 1.0f);
  const float amplitude = (kDutyAmplitude + dutyBoost) * fminf(elapsed / 220.0f, 1.0f);
  theta = fmodf(theta + (kTwoPi * kPolePairs * rampRpm / 60.0f) * (stepUs * 1e-6f),
                kTwoPi);
  if (!setMotorField(theta, amplitude)) {
    stopDrive("PWM update fault");
    return;
  }
  updateRunLed(now);
}

void serviceButton(uint32_t now) {
  const bool pressed = gpio_get_level(kBootButton) == 0;
  if (pressed != buttonRaw) {
    buttonRaw = pressed;
    buttonChangedMs = now;
  }
  if (buttonRaw == buttonStable || now - buttonChangedMs < 30) {
    return;
  }
  buttonStable = buttonRaw;

  if (buttonStable) {
    buttonCanStart = mode == Mode::Idle;
    buttonPressedMs = now;
    if (!buttonCanStart) {
      stopDrive("BOOT button");
    }
  } else {
    if (buttonCanStart && now - buttonPressedMs >= kButtonHoldMs) {
      startDrive(Mode::Bench, 0, kBenchSettings);
    }
    buttonCanStart = false;
  }
}

const char* driveModeName() {
  switch (mode) {
    case Mode::Idle: return "idle";
    case Mode::Bench: return "bench";
    case Mode::Spin: return "spin";
    case Mode::SpinRaw: return "spin_raw";
    case Mode::Closed: return "closed";
  }
  return "idle";
}

void printTelemetry() {
  const bool aligning = mode == Mode::Closed && closedLoop.direction == 0;
  const float measured = mode == Mode::Closed && !aligning ? closedLoop.direction * rpm : rpm;
  const bool tracking = mode == Mode::Closed && !aligning;
  Serial.printf("LIVE rpm=%.2f valid=%u mode=%s ready=%u ref=%.1f amp=%.2f sample_us=%lu\n",
                measured, static_cast<unsigned>(haveAngle), aligning ? "aligning" : driveModeName(),
                static_cast<unsigned>(pwmReady && cutoff != nullptr), tracking ? closedLoop.referenceRpm : 0.0f,
                tracking ? closedLoop.amplitude * 100.0f : 0.0f,
                static_cast<unsigned long>(tracking ? closedLoop.longestSampleUs : 0));
}

void printStatus() {
  Serial.printf("BLDC_CONTROLLER 1.0 mode=%s ready=%u en=%d%d%d pwm_hz=%lu "
                "duty=%lu/%lu/%lu encoder=%s led=%u uptime_ms=%lu\n",
                driveModeName(), static_cast<unsigned>(pwmReady && cutoff != nullptr),
                gpio_get_level(kEnablePins[0]), gpio_get_level(kEnablePins[1]),
                gpio_get_level(kEnablePins[2]), static_cast<unsigned long>(
                    pwmReady ? ledc_get_freq(kSpeedMode, kPwmTimer) : 0),
                static_cast<unsigned long>(pwmReady ? ledc_get_duty(kSpeedMode, LEDC_CHANNEL_0) : 0),
                static_cast<unsigned long>(pwmReady ? ledc_get_duty(kSpeedMode, LEDC_CHANNEL_1) : 0),
                static_cast<unsigned long>(pwmReady ? ledc_get_duty(kSpeedMode, LEDC_CHANNEL_2) : 0),
                encoderName(encoderState), static_cast<unsigned>(ledOn),
                static_cast<unsigned long>(millis()));
  Serial.printf("Last stop: %s\n", lastStop);
  if (mode == Mode::Spin || mode == Mode::SpinRaw || mode == Mode::Closed) {
    const float measuredRpm = mode == Mode::Closed ? closedLoop.direction * rpm : rpm;
    if (activeDrive.durationMs == 0) {
      Serial.printf("Motor target_rpm=%u measured_rpm=%.1f duration=until_stop\n", activeDrive.targetRpm, measuredRpm);
    } else {
      Serial.printf("Motor target_rpm=%u measured_rpm=%.1f duration_s=%.1f\n",
                    activeDrive.targetRpm, measuredRpm, activeDrive.durationMs / 1000.0);
    }
  }
  if (mode == Mode::Closed) {
    Serial.printf("Closed loop aligned=%u reference_rpm=%.1f amplitude_pct=%.2f limit_pct=%.2f max_sample_us=%lu\n",
                  static_cast<unsigned>(closedLoop.direction != 0), closedLoop.referenceRpm,
                  100.0f * closedLoop.amplitude, 100.0f * closedLoop.amplitudeLimit,
                  static_cast<unsigned long>(closedLoop.longestSampleUs));
  }
}

void printEncoder() {
  if (encoderState == EncoderState::Ready) {
    Serial.printf("AS5600 raw=%u angle_deg=%.2f rpm=%.1f\n",
                  static_cast<unsigned>(angleRaw), angleRaw * (360.0f / 4096.0f), rpm);
  } else {
    Serial.printf("AS5600 %s at I2C address 0x36\n", encoderName(encoderState));
  }
  if (encoderState == EncoderState::MagnetFault || encoderState == EncoderState::WeakMagnet) {
    Serial.printf("AS5600 status=0x%02X detected=%u weak=%u strong=%u\n",
                  static_cast<unsigned>(encoderStatus),
                  static_cast<unsigned>((encoderStatus & kMagnetDetected) != 0),
                  static_cast<unsigned>((encoderStatus & kMagnetTooWeak) != 0),
                  static_cast<unsigned>((encoderStatus & kMagnetTooStrong) != 0));
    uint8_t status;
    uint8_t rawAngle[2];
    uint8_t gain;
    uint8_t magnitude[2];
    if (readEncoderRegisters(kStatusRegister, &status, 1) &&
        readEncoderRegisters(kRawAngleRegister, rawAngle, sizeof(rawAngle)) &&
        readEncoderRegisters(kGainRegister, &gain, 1) &&
        readEncoderRegisters(kMagnitudeRegister, magnitude, sizeof(magnitude))) {
      Serial.printf("AS5600 direct_status=0x%02X raw_angle=%u agc=%u magnitude=%u\n",
                    static_cast<unsigned>(status),
                    static_cast<unsigned>(encoderRegisterValue(rawAngle)),
                    static_cast<unsigned>(gain),
                    static_cast<unsigned>(encoderRegisterValue(magnitude)));
    } else {
      Serial.println("AS5600 diagnostic register read failed");
    }
  }
}

void selfTest() {
  if (mode != Mode::Idle || !pwmReady || cutoff == nullptr) {
    Serial.println("ERR selftest requires a ready, idle controller");
    return;
  }

  setEnablesLow();
  const bool zeroDuty = setDuties(0, 0, 0);
  const bool motorClock = ledc_set_freq(kSpeedMode, kPwmTimer, kMotorHz) == ESP_OK &&
                          ledc_get_freq(kSpeedMode, kPwmTimer) == kMotorHz;
  const bool benchClock = ledc_set_freq(kSpeedMode, kPwmTimer, kBenchHz) == ESP_OK &&
                          ledc_get_freq(kSpeedMode, kPwmTimer) == kBenchHz;
  bool disabled = true;
  for (unsigned i = 0; i < 3; ++i) {
    disabled &= gpio_get_level(kEnablePins[i]) == 0 &&
                ledc_get_duty(kSpeedMode, static_cast<ledc_channel_t>(i)) == 0;
  }

  if (zeroDuty && motorClock && benchClock && disabled) {
    Serial.println("PASS selftest: 1000 Hz and 20000 Hz clocks; EN=000; all duties zero");
  } else {
    stopDrive("selftest fault");
    Serial.println("ERR selftest failed");
  }
}

void selfTestCommutation() {
  if (mode != Mode::Idle || !pwmReady || commutation.timer == nullptr) {
    Serial.println("ERR fixed selftest requires an idle controller and commutation timer");
    return;
  }

  setEnablesLow();
  const uint32_t previousFrequency = ledc_get_freq(kSpeedMode, kPwmTimer);
  if (ledc_set_freq(kSpeedMode, kPwmTimer, kMotorHz) != ESP_OK ||
      !startCommutation({micros(), 0.0f, 0.0f, 0.0f, 0.0f})) {
    stopDrive("fixed selftest setup fault");
    Serial.println("ERR fixed selftest setup");
    return;
  }

  delay(4);
  const auto stats = stopCommutation();
  const bool timerFault = commutation.fault.exchange(nullptr) != nullptr;
  const bool zeroDuty = setDuties(0, 0, 0);
  // Let the zero duty latch at the next 20 kHz PWM cycle before restoring the prior carrier.
  delayMicroseconds(2 * 1000000 / kMotorHz);
  const bool frequencyRestored = ledc_set_freq(kSpeedMode, kPwmTimer, previousFrequency) == ESP_OK;
  bool disabled = true;
  for (unsigned phase = 0; phase < 3; ++phase) {
    disabled &= gpio_get_level(kEnablePins[phase]) == 0 &&
                ledc_get_duty(kSpeedMode, static_cast<ledc_channel_t>(phase)) == 0;
  }
  const float period = stats.meanPeriodUs();
  if (!zeroDuty || !frequencyRestored || !disabled) {
    stopDrive("fixed selftest PWM fault");
  }
  const bool pass = !timerFault && zeroDuty && frequencyRestored && disabled && stats.updates >= 6 &&
                    period >= 0.8f * kCommutationPeriodUs && period <= 1.2f * kCommutationPeriodUs;
  Serial.printf("%s selftest fixed: updates=%lu mean_us=%.1f max_gap_us=%lu en=%d%d%d\n",
                pass ? "PASS" : "ERR", static_cast<unsigned long>(stats.updates), period,
                static_cast<unsigned long>(stats.longestGapUs), gpio_get_level(kEnablePins[0]),
                gpio_get_level(kEnablePins[1]), gpio_get_level(kEnablePins[2]));
}

void skipSpaces(const char*& text) {
  while (*text == ' ') {
    ++text;
  }
}

bool readSpinOption(const char*& text, unsigned long& value) {
  skipSpaces(text);
  if (*text < '0' || *text > '9') {
    return false;
  }
  char* end = nullptr;
  value = std::strtoul(text, &end, 10);
  text = end;
  return *text == '\0' || *text == ' ';
}

bool readPhaseLead(const char*& text, long& value) {
  const char* digits = *text == '-' ? text + 1 : text;
  if (*digits < '0' || *digits > '9') {
    return false;
  }
  char* end = nullptr;
  value = std::strtol(text, &end, 10);
  text = end;
  return *text == '\0' || *text == ' ';
}

void handleSpinCommand(Mode requested, const char* args, bool hostGuarded) {
  const bool raw = requested == Mode::SpinRaw;
  const bool closed = requested == Mode::Closed;
  const char* commandName = closed ? "closed" : (raw ? "spin raw" : "spin");
  const unsigned minSeconds = closed ? 4 : 1;
  const unsigned minimumRpm = closed ? kMinClosedRpm : kMinSpinRpm;
  const unsigned standardMaxSeconds = closed ? kMaxClosedSeconds : (raw ? kMaxRawSpinSeconds : kMaxSpinSeconds);
  DriveSettings settings = closed ? kClosedDefaults : (raw ? kRawSpinDefaults : kSpinDefaults);
  skipSpaces(args);
  if (*args != '\0') {
    unsigned long targetRpm = 0;
    unsigned long seconds = 0;
    unsigned long tuningPercent = 0;
    long phaseLeadUs = kDefaultTuningPhaseLeadUs;
    bool fixedCommutation = false;
    bool allowHeadroom = false;
    bool smoothCommutation = false;
    bool parsed = readSpinOption(args, targetRpm);
    skipSpaces(args);
    constexpr char untilStop[] = "until-stop";
    const bool continuous = parsed && closed && hostGuarded &&
        strncmp(args, untilStop, sizeof(untilStop) - 1) == 0 &&
        (args[sizeof(untilStop) - 1] == '\0' || args[sizeof(untilStop) - 1] == ' ');
    if (continuous) {
      args += sizeof(untilStop) - 1;
    } else {
      parsed = parsed && readSpinOption(args, seconds);
    }
    skipSpaces(args);
    if (parsed && closed && *args != '\0') {
      if (!readSpinOption(args, tuningPercent) || tuningPercent < kMinTuningPercent) {
        Serial.printf("ERR closed tuning: minimum amplitude limit %u percent\n", kMinTuningPercent);
        return;
      }
      skipSpaces(args);
      const bool hasPhaseLead = *args != '\0';
      if (hasPhaseLead && !readPhaseLead(args, phaseLeadUs)) {
        Serial.println("ERR phase lead: use whole microseconds");
        return;
      }
      skipSpaces(args);
      if (strncmp(args, "fixed", 5) == 0 && (args[5] == '\0' || args[5] == ' ')) {
        fixedCommutation = true;
        args += 5;
        skipSpaces(args);
        if (strncmp(args, "headroom", 8) == 0 && (args[8] == '\0' || args[8] == ' ')) {
          if (targetRpm < kMinHeadroomTargetRpm) {
            Serial.printf("ERR fixed headroom requires at least %u rpm\n", kMinHeadroomTargetRpm);
            return;
          }
          allowHeadroom = true;
          args += 8;
        }
        skipSpaces(args);
        if (strncmp(args, "smooth", 6) == 0 && (args[6] == '\0' || args[6] == ' ')) {
          smoothCommutation = true;
          args += 6;
        }
      }
      const int minPhaseLeadUs = fixedCommutation ? kMinFixedPhaseLeadUs : kMinTuningPhaseLeadUs;
      if (hasPhaseLead && (targetRpm <= kHighSpeedTuningTargetRpm ||
                           phaseLeadUs < minPhaseLeadUs || phaseLeadUs > kMaxTuningPhaseLeadUs)) {
        Serial.printf("ERR phase lead: target above %u rpm, %d to %d us\n", kHighSpeedTuningTargetRpm,
                      minPhaseLeadUs, kMaxTuningPhaseLeadUs);
        return;
      }
    }
    const bool extendedFixedTuning = fixedCommutation && targetRpm > kMaxTuningRpm;
    const unsigned maxTuningRpm = fixedCommutation ? kMaxSpinRpm : kMaxTuningRpm;
    const unsigned fixedLimit = allowHeadroom ? kMaxHeadroomCommandPercent : kMaxFixedHighSpeedPercent;
    const unsigned maxTuningPercent = extendedFixedTuning ? fixedLimit : kMaxTuningPercent;
    const unsigned maxSeconds = extendedFixedTuning ? kMaxFixedHighSpeedSeconds : standardMaxSeconds;
    if (tuningPercent != 0 && (targetRpm > maxTuningRpm || tuningPercent > maxTuningPercent)) {
      Serial.printf("ERR closed tuning: max %u rpm, limit %u-%u percent\n",
                    maxTuningRpm, kMinTuningPercent, maxTuningPercent);
      return;
    }
    skipSpaces(args);
    if (!parsed || *args != '\0' || targetRpm < minimumRpm || targetRpm > kMaxSpinRpm ||
        (!continuous && (seconds < minSeconds || seconds > maxSeconds))) {
      Serial.printf("ERR use %s <rpm> <seconds> with whole numbers, %u-%u rpm and %u-%u seconds\n",
                    commandName, minimumRpm, kMaxSpinRpm, minSeconds, maxSeconds);
      return;
    }
    settings = {static_cast<uint32_t>(seconds * 1000), static_cast<unsigned>(targetRpm), tuningPercent * 0.01f,
                static_cast<int>(phaseLeadUs), fixedCommutation, allowHeadroom};
    settings.smoothCommutation = smoothCommutation;
  }
  settings.hostGuarded = hostGuarded;
  if (!startDrive(requested, 0, settings)) {
    const char* magnetRequirement = raw || closed ? "a stationary detected magnet" : "a stationary, valid AS5600";
    Serial.printf("ERR %s requires a ready, idle controller and %s\n", commandName, magnetRequirement);
    return;
  }
  if (settings.durationMs == 0) {
    Serial.printf("OK %s, %u rpm target, until stopped with host monitoring\n", commandName, settings.targetRpm);
  } else {
    Serial.printf("OK %s, %u rpm target, up to %.1f seconds\n",
                  commandName, settings.targetRpm, settings.durationMs / 1000.0);
  }
  if (closed && encoderState == EncoderState::WeakMagnet) {
    Serial.println("WARN AS5600 weak magnetic field; unloaded bench test only");
  }
  if (settings.tuningAmplitude > 0.0f) {
    Serial.printf("Closed-loop bench drive limit %.0f percent\n", 100.0f * settings.tuningAmplitude);
    if (settings.targetRpm > kHighSpeedTuningTargetRpm) {
      Serial.printf("OK closed timing lead_us=%d\n", settings.phaseLeadUs);
    }
    if (settings.allowHeadroom) {
      Serial.println("OK fixed headroom enabled");
    }
    if (settings.smoothCommutation) {
      Serial.println("OK smooth commutation angle tracking enabled");
    }
  }
}

void handleCommand(const char* text) {
  if (strcmp(text, "status") == 0) {
    printStatus();
  } else if (strcmp(text, "telemetry") == 0) {
    printTelemetry();
  } else if (strcmp(text, "alive") == 0) {
    if (mode == Mode::Closed && activeDrive.hostGuarded) {
      if (activeDrive.durationMs == 0 &&
          (cutoffExpired.load() || millis() - hostGuardAtMs >= kHostGuardTimeoutMs ||
           esp_timer_restart(cutoff, static_cast<uint64_t>(kHostGuardTimeoutMs) * 1000) != ESP_OK)) {
        stopDrive("current monitor heartbeat lost");
        return;
      }
      hostGuardAtMs = millis();
    }
  } else if (strcmp(text, "encoder") == 0) {
    printEncoder();
  } else if (strcmp(text, "selftest") == 0) {
    selfTest();
  } else if (strcmp(text, "selftest fixed") == 0) {
    selfTestCommutation();
  } else if (strcmp(text, "stop") == 0) {
    stopDrive("serial stop");
    Serial.println("OK outputs disabled");
  } else if (strcmp(text, "help") == 0) {
    Serial.println("status | telemetry | encoder | selftest | bench u | bench v | bench w | spin | spin raw | closed | stop");
    Serial.println("bench = 15 s, motor disconnected");
    Serial.printf("spin [rpm seconds]: defaults to 120 rpm, 6.5 s; %u-%u rpm, 1-%u s\n",
                  kMinSpinRpm, kMaxSpinRpm, kMaxSpinSeconds);
    Serial.printf("spin raw [rpm seconds]: defaults to 60 rpm, 3 s; %u-%u rpm, 1-%u s\n",
                  kMinSpinRpm, kMaxSpinRpm, kMaxRawSpinSeconds);
    Serial.printf("closed [rpm seconds]: starts with rotor alignment; %u-%u rpm, 4-%u s\n",
                  kMinClosedRpm, kMaxSpinRpm, kMaxClosedSeconds);
    Serial.println("closed <rpm> <seconds> <limit_pct> [lead_us [fixed [headroom] [smooth]]]: unloaded phase-current tuning");
    Serial.println("guard closed <rpm> until-stop: continuous closed loop with a current-monitor heartbeat");
    Serial.printf("fixed above %u rpm: up to %u rpm, %u seconds, %u percent amplitude\n",
                  kMaxTuningRpm, kMaxSpinRpm, kMaxFixedHighSpeedSeconds, kMaxFixedHighSpeedPercent);
    Serial.printf("fixed headroom: up to %u percent commanded amplitude with phase duties held in range\n",
                  kMaxHeadroomCommandPercent);
    Serial.println("selftest fixed: check the commutation timer with all phase enables low");
  } else if (strcmp(text, "bench") == 0 ||
             (strncmp(text, "bench ", 6) == 0 && strlen(text) == 7 &&
              text[6] >= 'u' && text[6] <= 'w')) {
    const unsigned phase = strlen(text) == 5 ? 0 : static_cast<unsigned>(text[6] - 'u');
    if (startDrive(Mode::Bench, phase, kBenchSettings)) {
      Serial.printf("OK phase %c, 1000 Hz, 50 percent, 15 seconds\n", 'U' + phase);
    } else {
      Serial.println("ERR bench requires a ready, idle controller");
    }
  } else if (strcmp(text, "spin raw") == 0 || strncmp(text, "spin raw ", 9) == 0) {
    handleSpinCommand(Mode::SpinRaw, text + 8, false);
  } else if (strcmp(text, "guard closed") == 0 || strncmp(text, "guard closed ", 13) == 0) {
    handleSpinCommand(Mode::Closed, text + 12, true);
  } else if (strcmp(text, "closed") == 0 || strncmp(text, "closed ", 7) == 0) {
    handleSpinCommand(Mode::Closed, text + 6, false);
  } else if (strcmp(text, "spin") == 0 || strncmp(text, "spin ", 5) == 0) {
    handleSpinCommand(Mode::Spin, text + 4, false);
  } else {
    Serial.println("ERR unknown command; type help");
  }
}

void serviceConsole() {
  for (unsigned count = 0; count < 64 && Serial.available() > 0; ++count) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (commandTooLong) {
        Serial.println("ERR command too long");
      } else if (commandLength > 0) {
        command[commandLength] = '\0';
        handleCommand(command);
      }
      commandLength = 0;
      commandTooLong = false;
    } else if (!commandTooLong) {
      if (commandLength + 1 < sizeof(command)) {
        command[commandLength++] = ch;
      } else {
        commandTooLong = true;
      }
    }
  }
}

}  // namespace

void setup() {
  // Set the output latch low before enabling each GPIO output.
  for (gpio_num_t pin : kEnablePins) {
    gpio_set_level(pin, 0);
    gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT);
  }
  gpio_set_level(kRunLed, 0);
  gpio_set_direction(kRunLed, GPIO_MODE_OUTPUT);
  gpio_set_direction(kBootButton, GPIO_MODE_INPUT);
  gpio_set_pull_mode(kBootButton, GPIO_PULLUP_ONLY);
  buttonRaw = buttonStable = gpio_get_level(kBootButton) == 0;

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  pwmReady = setupPwm();
  i2cReady = Wire.begin(kSda, kScl, kEncoderClockHz);
  Wire.setTimeOut(5);

  esp_timer_create_args_t timer{};
  timer.callback = onCutoff;
  timer.name = "drive_cutoff";
  if (esp_timer_create(&timer, &cutoff) != ESP_OK) {
    cutoff = nullptr;
  }
  commutation.mutex = xSemaphoreCreateMutex();
  if (commutation.mutex != nullptr) {
    esp_timer_create_args_t commutationTimer{};
    commutationTimer.callback = onCommutation;
    commutationTimer.dispatch_method = ESP_TIMER_TASK;
    commutationTimer.name = "commutation";
    commutationTimer.skip_unhandled_events = true;
    if (esp_timer_create(&commutationTimer, &commutation.timer) != ESP_OK) {
      commutation.timer = nullptr;
    }
  }
  Serial.println("BLDC controller ready in idle. Type help or status.");
}

void loop() {
  const uint32_t now = millis();
  serviceButton(now);
  sampleEncoder(now);
  serviceDrive(millis());
  serviceConsole();
  delay(1);
}
