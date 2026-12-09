#include <Arduino.h>
#include <DHT.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr uint8_t DHT_PIN = 4;
constexpr uint32_t DHT_READ_INTERVAL_MS = 2000;
constexpr float MIN_MANUAL_TEMP_C = -40.0f;
constexpr float MAX_MANUAL_TEMP_C = 80.0f;

DHT dht(DHT_PIN, DHT11);
uint32_t lastDhtRead = 0;
float currentTemperatureC = 0.0f;
float manualTemperatureC = 0.0f;
bool temperatureValid = false;
bool manualOverride = false;
char serialLine[32] = {};
size_t serialLineLength = 0;
bool discardingSerialLine = false;

void processSerialLine(char *line) {
  if (line[0] == '\0') {
    return;
  }

  if (strcmp(line, "AUTO") == 0 || strcmp(line, "auto") == 0) {
    manualOverride = false;
    temperatureValid = false;
    lastDhtRead = millis() - DHT_READ_INTERVAL_MS;
    Serial.println("Temperature source: DHT11.");
    return;
  }

  char *valueStart = line;
  if ((line[0] == 'T' || line[0] == 't') &&
      isspace(static_cast<unsigned char>(line[1]))) {
    valueStart = line + 1;
  }

  char *valueEnd = nullptr;
  const float value = strtof(valueStart, &valueEnd);

  while (isspace(static_cast<unsigned char>(*valueEnd))) {
    ++valueEnd;
  }

  if (valueEnd == valueStart || *valueEnd != '\0' || !isfinite(value) ||
      value < MIN_MANUAL_TEMP_C || value > MAX_MANUAL_TEMP_C) {
    Serial.println("Invalid input. Enter a temperature from -40 to 80 C, or AUTO.");
    return;
  }

  manualOverride = true;
  temperatureValid = true;
  manualTemperatureC = value;
  currentTemperatureC = value;
  Serial.print("Manual temperature: ");
  Serial.print(value, 1);
  Serial.println(" C. Enter AUTO to use the DHT11.");
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());

    if (character == '\r') {
      continue;
    }

    if (character == '\n') {
      if (!discardingSerialLine) {
        serialLine[serialLineLength] = '\0';
        processSerialLine(serialLine);
      }
      serialLineLength = 0;
      discardingSerialLine = false;
      continue;
    }

    if (!discardingSerialLine) {
      if (serialLineLength < sizeof(serialLine) - 1) {
        serialLine[serialLineLength++] = character;
      } else {
        serialLineLength = 0;
        discardingSerialLine = true;
        Serial.println("Serial command too long.");
      }
    }
  }
}
}

void initializeDHT11() {
  dht.begin();
  lastDhtRead = millis() - DHT_READ_INTERVAL_MS;
  Serial.println("Enter a temperature (e.g. 25) or AUTO to use the DHT11.");
}

bool updateTemperature(float &temperatureC) {
  readSerialCommands();

  if (manualOverride) {
    temperatureC = manualTemperatureC;
    return true;
  }

  const uint32_t now = millis();
  if (now - lastDhtRead >= DHT_READ_INTERVAL_MS) {
    lastDhtRead = now;

    const float humidity = dht.readHumidity();
    const float measuredTemperatureC = dht.readTemperature();

    if (isnan(humidity) || isnan(measuredTemperatureC)) {
      temperatureValid = false;
      Serial.println("DHT11 read failed; check the sensor wiring.");
    } else {
      currentTemperatureC = measuredTemperatureC;
      temperatureValid = true;

      Serial.print("DHT11 temperature: ");
      Serial.print(currentTemperatureC, 1);
      Serial.print(" C, humidity: ");
      Serial.print(humidity, 1);
      Serial.println("%");
    }
  }

  if (!temperatureValid) {
    return false;
  }

  temperatureC = currentTemperatureC;
  return true;
}