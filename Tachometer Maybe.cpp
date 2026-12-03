// ESP32 Arduino (Arduino-ESP32 core 3.x)
// Closed-loop fan speed control using the tachometer and PWM inputs.

constexpr uint8_t TACH_PIN = 27;
constexpr uint8_t PWM_PIN = 26;
constexpr uint8_t TACH_PULSES_PER_REV = 2;  // Most PC fans produce 2 pulses/revolution.
constexpr uint32_t PWM_FREQUENCY = 25000;    // Standard 4-wire fan PWM frequency.
constexpr uint8_t PWM_RESOLUTION = 8;
constexpr uint8_t MIN_DUTY = 0;
constexpr uint8_t MAX_DUTY = 255;
constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;
constexpr float TARGET_RPM = 1800.0f;

volatile uint32_t tachPulses = 0;
uint32_t lastSampleMs = 0;
uint8_t duty = 120;

void IRAM_ATTR onTachPulse() {
	++tachPulses;
}

void setup() {
	Serial.begin(115200);
	pinMode(TACH_PIN, INPUT_PULLUP);  // Use a pull-up if the tach output is open-collector.
	attachInterrupt(digitalPinToInterrupt(TACH_PIN), onTachPulse, FALLING);

	// For a 4-wire fan, use an open-collector/open-drain transistor interface on PWM_PIN;
	// do not connect the fan's 5 V PWM signal directly to the ESP32.
	if (!ledcAttach(PWM_PIN, PWM_FREQUENCY, PWM_RESOLUTION)) {
		Serial.println("Failed to initialize PWM");
		while (true) delay(1000);
	}
	ledcWrite(PWM_PIN, duty);
	lastSampleMs = millis();
}

void loop() {
	const uint32_t now = millis();
	if (now - lastSampleMs < SAMPLE_INTERVAL_MS) return;

	uint32_t pulses;
	noInterrupts();
	pulses = tachPulses;
	tachPulses = 0;
	interrupts();

	const float elapsedSeconds = (now - lastSampleMs) / 1000.0f;
	lastSampleMs = now;
	const float rpm = (pulses / static_cast<float>(TACH_PULSES_PER_REV)) *
										(60.0f / elapsedSeconds);

	// Simple proportional controller: raise PWM when below target, lower it when above.
	const float error = TARGET_RPM - rpm;
	int adjustedDuty = static_cast<int>(duty) + static_cast<int>(error * 0.02f);
	duty = constrain(adjustedDuty, MIN_DUTY, MAX_DUTY);
	ledcWrite(PWM_PIN, duty);

	Serial.printf("RPM: %.0f, PWM duty: %u/255\n", rpm, duty);
}
