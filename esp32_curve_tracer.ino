/*
  ESP32 transistor/diode curve tracer

  Target: classic ESP32 DevKit with DAC support (GPIO25 and GPIO26).

  Wiring assumptions:
    GPIO25 -> OPA197 non-inverting input. Configure the op amp for gain 3
             (10 kOhm from inverting input to ground, 20 kOhm feedback).
    Power the OPA197 from the isolated 12 V supply; its output drives the
    collector through the specified 2.2 kOhm resistor.
    GPIO26 -> base through 10 kOhm; connect 100 kOhm from base to emitter.
    Emitter -> 100 Ohm sense resistor -> ground.
    Collector -> GPIO34 through a 100 kOhm / 33 kOhm divider
                (100 kOhm from collector to GPIO34, 33 kOhm from GPIO34
                to ground).
    Emitter/sense-resistor top -> GPIO35.
    Join the ESP32, op amp, and measurement-circuit low-voltage grounds.
    Keep the isolated 12 V supply and the transistor wiring within the
    ratings of the circuit components. Never apply more than 3.3 V to an
    ESP32 ADC pin; verify divider wiring before powering the board.

  The scale constants below are starting estimates, not calibrated values.
  ESP32 ADC readings vary between chips and with attenuation; calibrate
  against a meter before relying on reported voltages or currents.

  Serial output at 115200 baud is CSV. Each row is one operating point,
  suitable for plotting vce_V against ic_mA and grouping by base_dac.
*/

#include <Arduino.h>

namespace {

constexpr uint8_t COLLECTOR_DAC_PIN = 25;
constexpr uint8_t BASE_DAC_PIN = 26;
constexpr uint8_t COLLECTOR_ADC_PIN = 34;
constexpr uint8_t EMITTER_ADC_PIN = 35;

constexpr uint16_t DAC_MAX = 255;
constexpr uint16_t DAC_FULL_SCALE_COUNTS = 255;
constexpr uint16_t ADC_MAX_COUNTS = 4095;
constexpr uint8_t COLLECTOR_DAC_STEP = 8;
constexpr uint8_t BASE_DAC_STEP = 16;
constexpr uint8_t ADC_SAMPLES = 8;
constexpr uint16_t SETTLE_TIME_MS = 5;

constexpr float DAC_FULL_SCALE_V = 3.3f;
constexpr float ADC_FULL_SCALE_V = 3.3f;
constexpr float COLLECTOR_AMPLIFIER_GAIN = 3.0f;
constexpr float COLLECTOR_DIVIDER_TOP_OHMS = 100000.0f;
constexpr float COLLECTOR_DIVIDER_BOTTOM_OHMS = 33000.0f;
constexpr float EMITTER_SENSE_RESISTOR_OHMS = 100.0f;

constexpr float COLLECTOR_DIVIDER_RATIO =
    (COLLECTOR_DIVIDER_TOP_OHMS + COLLECTOR_DIVIDER_BOTTOM_OHMS) /
    COLLECTOR_DIVIDER_BOTTOM_OHMS;

uint16_t readAverageAdc(uint8_t pin) {
  uint32_t total = 0;
  for (uint8_t sample = 0; sample < ADC_SAMPLES; ++sample) {
    total += analogRead(pin);
    delay(1);
  }
  return static_cast<uint16_t>(total / ADC_SAMPLES);
}

float adcCountsToPinVolts(uint16_t counts) {
  return static_cast<float>(counts) * ADC_FULL_SCALE_V /
         static_cast<float>(ADC_MAX_COUNTS);
}

float dacCountsToVolts(uint16_t counts) {
  return static_cast<float>(counts) * DAC_FULL_SCALE_V /
         static_cast<float>(DAC_FULL_SCALE_COUNTS);
}

void printSample(uint8_t baseDac, uint8_t collectorDac) {
  dacWrite(COLLECTOR_DAC_PIN, collectorDac);
  delay(SETTLE_TIME_MS);

  const float collectorPinVolts =
      adcCountsToPinVolts(readAverageAdc(COLLECTOR_ADC_PIN));
  const float emitterVolts =
      adcCountsToPinVolts(readAverageAdc(EMITTER_ADC_PIN));
  const float collectorVolts = collectorPinVolts * COLLECTOR_DIVIDER_RATIO;
  const float vceVolts = collectorVolts - emitterVolts;
  const float collectorCurrentMilliAmps =
      (emitterVolts / EMITTER_SENSE_RESISTOR_OHMS) * 1000.0f;

  Serial.print(baseDac);
  Serial.print(',');
  Serial.print(dacCountsToVolts(baseDac), 3);
  Serial.print(',');
  Serial.print(collectorDac);
  Serial.print(',');
  Serial.print(dacCountsToVolts(collectorDac) * COLLECTOR_AMPLIFIER_GAIN, 3);
  Serial.print(',');
  Serial.print(vceVolts, 3);
  Serial.print(',');
  Serial.println(collectorCurrentMilliAmps, 3);
}

void sweepCollector(uint8_t baseDac) {
  uint16_t collectorDac = 0;
  for (; collectorDac <= DAC_MAX; collectorDac += COLLECTOR_DAC_STEP) {
    printSample(baseDac, static_cast<uint8_t>(collectorDac));
  }
  if ((DAC_MAX % COLLECTOR_DAC_STEP) != 0) {
    printSample(baseDac, static_cast<uint8_t>(DAC_MAX));
  }
}

void sweepBaseDrive() {
  uint16_t baseDac = 0;
  for (; baseDac <= DAC_MAX; baseDac += BASE_DAC_STEP) {
    dacWrite(BASE_DAC_PIN, static_cast<uint8_t>(baseDac));
    delay(SETTLE_TIME_MS);
    sweepCollector(static_cast<uint8_t>(baseDac));
  }
  if ((DAC_MAX % BASE_DAC_STEP) != 0) {
    dacWrite(BASE_DAC_PIN, static_cast<uint8_t>(DAC_MAX));
    delay(SETTLE_TIME_MS);
    sweepCollector(static_cast<uint8_t>(DAC_MAX));
  }
}

}  // namespace

void setup() {
  dacWrite(COLLECTOR_DAC_PIN, 0);
  dacWrite(BASE_DAC_PIN, 0);

  analogReadResolution(12);
  analogSetPinAttenuation(COLLECTOR_ADC_PIN, ADC_11db);
  analogSetPinAttenuation(EMITTER_ADC_PIN, ADC_11db);

  Serial.begin(115200);
  delay(250);
  Serial.println("# ESP32 curve tracer; ADC/DAC scaling is approximate.");
  Serial.println(
      "base_dac,base_cmd_V,collector_dac,collector_cmd_V,vce_V,ic_mA");
}

void loop() {
  sweepBaseDrive();
  dacWrite(COLLECTOR_DAC_PIN, 0);
  dacWrite(BASE_DAC_PIN, 0);
  delay(1000);
}
