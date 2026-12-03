#include <Arduino.h>
#include <esp_timer.h>

const int PWM_PIN = 18;
const int TACH_PIN = 27;

const int PWM_FREQ = 25000;
const int PWM_RES = 8;
const int MIN_FAN_DUTY = 64;
const int MAX_FAN_DUTY = 255;
const bool PWM_INVERTED = true;

const uint32_t TACH_DEBOUNCE_US = 4000;
const uint8_t TACH_PULSES_PER_REVOLUTION = 2;
const uint32_t RPM_INTERVAL_MS = 2000;
const uint32_t RPM_TEST_STEP_MS = 20000;

portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t tachPulseCount = 0;
volatile uint32_t lastTachPulseTime = 0;

uint32_t lastRpmRead = 0;
uint32_t testStepStarted = 0;
int currentDuty = MAX_FAN_DUTY;

const int TEST_DUTIES[] = {
  0,
  MIN_FAN_DUTY,
  128,
  192,
  MAX_FAN_DUTY
};
const uint8_t TEST_DUTY_COUNT =
  sizeof(TEST_DUTIES) / sizeof(TEST_DUTIES[0]);
uint8_t testStep = 0;

void IRAM_ATTR tachISR() {
  const uint32_t currentTime = static_cast<uint32_t>(esp_timer_get_time());
  portENTER_CRITICAL_ISR(&tachMux);
  if (currentTime - lastTachPulseTime >= TACH_DEBOUNCE_US) {
    tachPulseCount = tachPulseCount + 1;
    lastTachPulseTime = currentTime;
  }
  portEXIT_CRITICAL_ISR(&tachMux);
}

void setFanDuty(int duty) {
  duty = constrain(duty, 0, MAX_FAN_DUTY);
  currentDuty = duty;
  const int outputDuty = PWM_INVERTED ? MAX_FAN_DUTY - duty : duty;
  ledcWrite(PWM_PIN, outputDuty);
}

void setup() {
  Serial.begin(115200);

  pinMode(TACH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PIN), tachISR, FALLING);

  if (!ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES)) {
    Serial.println("ERROR: Failed to attach PWM output.");
    while (true) {
      delay(1000);
    }
  }

  testStepStarted = millis();
  setFanDuty(TEST_DUTIES[testStep]);
  Serial.println("Fan tachometer/PWM test started.");
  Serial.print("Fan speed request: ");
  Serial.print((currentDuty * 100.0) / MAX_FAN_DUTY, 1);
  Serial.print("%, inverted PWM output: ");
  Serial.print(((PWM_INVERTED ? MAX_FAN_DUTY - currentDuty : currentDuty) * 100.0) / MAX_FAN_DUTY, 1);
  Serial.println("%");
}

void loop() {
  const uint32_t now = millis();

  if (now - testStepStarted >= RPM_TEST_STEP_MS) {
    testStepStarted = now;
    testStep = (testStep + 1) % TEST_DUTY_COUNT;
    setFanDuty(TEST_DUTIES[testStep]);
    Serial.println("Advancing PWM test step.");
    Serial.print("Fan speed request: ");
    Serial.print((currentDuty * 100.0) / MAX_FAN_DUTY, 1);
    Serial.print("%, inverted PWM output: ");
    Serial.print(((PWM_INVERTED ? MAX_FAN_DUTY - currentDuty : currentDuty) * 100.0) / MAX_FAN_DUTY, 1);
    Serial.println("%");
  }

  if (now - lastRpmRead >= RPM_INTERVAL_MS) {
    portENTER_CRITICAL(&tachMux);
    const uint32_t pulses = tachPulseCount;
    tachPulseCount = 0;
    portEXIT_CRITICAL(&tachMux);

    const uint32_t elapsedMs = now - lastRpmRead;
    lastRpmRead = now;
    const float currentRpm = (pulses * 60000.0) /
                             (TACH_PULSES_PER_REVOLUTION * elapsedMs);

    Serial.print("Fan RPM: ");
    Serial.print(currentRpm, 0);
    Serial.print(", PWM target: ");
    Serial.print((currentDuty * 100.0) / MAX_FAN_DUTY, 1);
    Serial.print("%, tach pulses: ");
    Serial.println(pulses);
  }
}
