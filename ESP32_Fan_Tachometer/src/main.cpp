#include <Arduino.h>
#include <esp_timer.h>

const int PWM_PIN = 18;
const int TACH_PIN = 27;

const int PWM_FREQ = 25000;
const int PWM_RES = 8;
const int MAX_FAN_DUTY = 255;
const bool PWM_INVERTED = true;

const uint32_t TACH_DEBOUNCE_US = 4000;
const uint8_t TACH_PULSES_PER_REVOLUTION = 2;
const uint32_t RPM_INTERVAL_MS = 2000;
const uint32_t RAMP_INTERVAL_MS = 1000;

portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t tachPulseCount = 0;
volatile uint32_t lastTachPulseTime = 0;

uint32_t lastRpmRead = 0;
uint32_t lastRampStep = 0;
uint8_t speedRequestPercent = 0;
int8_t rampDirection = 1;
int currentDuty = 0;

int pwmOutputDutyFor(int duty) {
  return PWM_INVERTED ? MAX_FAN_DUTY - duty : duty;
}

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
  ledcWrite(PWM_PIN, pwmOutputDutyFor(duty));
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

  lastRampStep = millis();
  setFanDuty(0);
  Serial.println("Fan tachometer/PWM ramp test started.");
  Serial.println("Speed request: 0%, increasing by 1% per second.");
  Serial.print("Electrical PWM output duty: ");
  Serial.print((pwmOutputDutyFor(currentDuty) * 100.0) / MAX_FAN_DUTY, 1);
  Serial.println("%");
}

void loop() {
  const uint32_t now = millis();

  if (now - lastRampStep >= RAMP_INTERVAL_MS) {
    lastRampStep = now;
    if (speedRequestPercent == 100) {
      rampDirection = -1;
    } else if (speedRequestPercent == 0) {
      rampDirection = 1;
    }

    speedRequestPercent += rampDirection;
    const int nextDuty = (MAX_FAN_DUTY * speedRequestPercent + 50) / 100;
    setFanDuty(nextDuty);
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
    Serial.print(", speed request: ");
    Serial.print(speedRequestPercent);
    Serial.print("%, PWM command duty: ");
    Serial.print((currentDuty * 100.0) / MAX_FAN_DUTY, 1);
    Serial.print("%, inverted electrical output duty: ");
    Serial.print((pwmOutputDutyFor(currentDuty) * 100.0) / MAX_FAN_DUTY, 1);
    Serial.print("%, tach pulses: ");
    Serial.println(pulses);
  }
}
