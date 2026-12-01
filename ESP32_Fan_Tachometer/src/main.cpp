#include <Arduino.h>
#include <DHT.h>
#include <esp_timer.h>
#include <math.h>

const int PWM_PIN = 18;
const int TACH_PIN = 27;
const int DHT_PIN = 4;
const int DHT_TYPE = DHT22;

const int PWM_FREQ = 25000;
const int PWM_RES = 8;
const int MIN_FAN_DUTY = 64;
const int MAX_FAN_DUTY = 255;
const bool PWM_INVERTED = true;

const float FAN_START_TEMP_C = 30.0;
const float FAN_FULL_SPEED_TEMP_C = 40.0;
const uint32_t TACH_DEBOUNCE_US = 4000;
const uint8_t TACH_PULSES_PER_REVOLUTION = 2;
const uint32_t TEMP_INTERVAL_MS = 2000;
const uint32_t RPM_INTERVAL_MS = 1000;

DHT temperatureSensor(DHT_PIN, DHT_TYPE);
portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t tachPulseCount = 0;
volatile uint32_t lastTachPulseTime = 0;

uint32_t lastTemperatureRead = 0;
uint32_t lastRpmRead = 0;
int currentDuty = MAX_FAN_DUTY;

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

int dutyForTemperature(float temperatureC) {
  if (temperatureC < FAN_START_TEMP_C) {
    return 0;
  }
  if (temperatureC >= FAN_FULL_SPEED_TEMP_C) {
    return MAX_FAN_DUTY;
  }

  const float fraction = (temperatureC - FAN_START_TEMP_C) /
                         (FAN_FULL_SPEED_TEMP_C - FAN_START_TEMP_C);
  return MIN_FAN_DUTY +
         static_cast<int>(fraction * (MAX_FAN_DUTY - MIN_FAN_DUTY));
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

  temperatureSensor.begin();
  setFanDuty(MAX_FAN_DUTY);
  Serial.println("Fan controller started; running full speed until temperature is valid.");
}

void loop() {
  const uint32_t now = millis();

  if (now - lastTemperatureRead >= TEMP_INTERVAL_MS) {
    lastTemperatureRead = now;
    const float temperatureC = temperatureSensor.readTemperature();

    if (isnan(temperatureC)) {
      Serial.println("ERROR: DHT22 read failed; setting fan to full speed.");
      setFanDuty(MAX_FAN_DUTY);
    } else {
      setFanDuty(dutyForTemperature(temperatureC));
      Serial.print("Temperature: ");
      Serial.print(temperatureC, 1);
      Serial.print(" C, PWM target: ");
      Serial.print((currentDuty * 100.0) / MAX_FAN_DUTY, 1);
      Serial.println("%");
    }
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
    Serial.println("%");
  }
}
