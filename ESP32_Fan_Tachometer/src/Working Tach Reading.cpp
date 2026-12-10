#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <esp_timer.h>
#include <math.h>
#include <Wire.h>

void initializeDHT11();
bool updateTemperature(float & temperatureC);

const int PWM_PIN = 18;
const int TACH_PIN = 27;
const int OLED_SDA_PIN = 21;
const int OLED_SCL_PIN = 22;
const uint8_t OLED_I2C_ADDRESS = 0x3C;
const int OLED_WIDTH = 128;
const int OLED_HEIGHT = 64;

const int PWM_FREQ = 25000;
const int PWM_RES = 8;
const int MAX_FAN_DUTY = 255;
const bool PWM_INVERTED = true;

const uint32_t TACH_DEBOUNCE_US = 4000;
const uint8_t TACH_PULSES_PER_REVOLUTION = 2;
const uint32_t RPM_INTERVAL_MS = 2000;
const float MIN_TEMP_C = 20.0f;
const float MAX_TEMP_C = 30.0f;
const float MIN_TARGET_RPM = 1500.0f;
const float MAX_TARGET_RPM = 4000.0f;
const float RPM_KP = 0.03f;
const float RPM_KI = 0.005f;
const float RPM_DEADBAND = 40.0f;
const float MIN_RUNNING_DUTY_PERCENT = 20.0f;

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool displayReady = false;

portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t tachPulseCount = 0;
volatile uint32_t lastTachPulseTime = 0;

uint32_t lastRpmRead = 0;
int currentDutyPercent = 0;
float rpmIntegral = 0.0f;
bool fanWasOff = true;

int pwmOutputDutyFor(int duty) {
  return PWM_INVERTED ? MAX_FAN_DUTY - duty : duty;
}

float targetRpmForTemperature(float temperatureC) {
  if (temperatureC <= MIN_TEMP_C) {
    return 0.0f;
  }
  if (temperatureC >= MAX_TEMP_C) {
    return MAX_TARGET_RPM;
  }

  const float temperatureFraction =
      (temperatureC - MIN_TEMP_C) / (MAX_TEMP_C - MIN_TEMP_C);
  return MIN_TARGET_RPM +
         temperatureFraction * (MAX_TARGET_RPM - MIN_TARGET_RPM);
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

void setFanDutyPercent(int dutyPercent) {
  dutyPercent = constrain(dutyPercent, 0, 100);
  currentDutyPercent = dutyPercent;
  const int duty = (MAX_FAN_DUTY * dutyPercent + 50) / 100;
  ledcWrite(PWM_PIN, pwmOutputDutyFor(duty));
}

int calculateDutyPercent(float targetRpm, float measuredRpm) {
  if (targetRpm <= 0.0f) {
    rpmIntegral = 0.0f;
    fanWasOff = true;
    return 0;
  }

  if (fanWasOff) {
    fanWasOff = false;
    rpmIntegral = 0.0f;
    return 100;
  }

  float error = targetRpm - measuredRpm;
  if (fabsf(error) < RPM_DEADBAND) {
    error = 0.0f;
  }

  rpmIntegral = constrain(rpmIntegral + RPM_KI * error, -30.0f, 30.0f);
  const float feedForwardPercent =
      (targetRpm / MAX_TARGET_RPM) * 100.0f;
  const float dutyPercent =
      feedForwardPercent + RPM_KP * error + rpmIntegral;
  return constrain(static_cast<int>(lroundf(dutyPercent)),
                   static_cast<int>(MIN_RUNNING_DUTY_PERCENT), 100);
}

void updateOledDisplay(bool temperatureValid, float temperatureC,
                       float targetRpm, float measuredRpm) {
  if (!displayReady) {
    return;
  }

  display.clearDisplay();
  display.setCursor(0, 0);
  display.setTextSize(2);
  display.print("Temp:");
  if (temperatureValid) {
    display.print(temperatureC, 1);
    display.println("C");
  } else {
    display.println("Sensor error");
  }

  display.print("PWM:");
  display.print(currentDutyPercent);
  display.println("%");

  //display.print("Target RPM: ");
  //display.println(targetRpm, 0);

  display.print("RPM:");
  display.println(measuredRpm, 0);
  display.display();
}

void setup() {
  Serial.begin(115200);
  initializeDHT11();

  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (displayReady) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Fan controller");
    display.println("Waiting for readings");
    display.display();
  } else {
    Serial.println("ERROR: OLED initialization failed; continuing without display.");
  }

  pinMode(TACH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PIN), tachISR, FALLING);

  if (!ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES)) {
    Serial.println("ERROR: Failed to attach PWM output.");
    while (true) {
      delay(1000);
    }
  }

  lastRpmRead = millis();
  setFanDutyPercent(0);
  Serial.println("Temperature-controlled fan test started.");
  Serial.println("Fan is off at or below 20 C; target RPM rises to 4000 at 30 C.");
}

void loop() {
  const uint32_t now = millis();
  float temperatureC = 0.0f;
  const bool temperatureValid = updateTemperature(temperatureC);

  if (now - lastRpmRead >= RPM_INTERVAL_MS) {
    portENTER_CRITICAL(&tachMux);
    const uint32_t pulses = tachPulseCount;
    tachPulseCount = 0;
    portEXIT_CRITICAL(&tachMux);

    const uint32_t elapsedMs = now - lastRpmRead;
    lastRpmRead = now;
    const float currentRpm = (pulses * 60000.0) /
                             (TACH_PULSES_PER_REVOLUTION * elapsedMs);
    const float controlTemperatureC =
        temperatureValid ? temperatureC : MAX_TEMP_C;
    const float targetRpm =
        targetRpmForTemperature(controlTemperatureC);
    setFanDutyPercent(calculateDutyPercent(targetRpm, currentRpm));
    updateOledDisplay(temperatureValid, temperatureC, targetRpm, currentRpm);

    Serial.print("Temperature: ");
    if (temperatureValid) {
      Serial.print(temperatureC, 1);
      Serial.print(" C");
    } else {
      Serial.print("unavailable (failsafe)");
    }
    Serial.print(", target RPM: ");
    Serial.print(targetRpm, 0);
    Serial.print(", measured RPM: ");
    Serial.print(currentRpm, 0);
    Serial.print(", PWM command: ");
    Serial.print(currentDutyPercent);
    Serial.print("%, tach pulses: ");
    Serial.println(pulses);
  }
}
