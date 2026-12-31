#include <Arduino.h>
#include <Wire.h>

// ==========================================
// 1. EDITABLE CONFIGURATION & TIMING
// ==========================================
const unsigned long BAUD_PI                  = 115200;
const unsigned long FLOATIE_OPEN_DURATION_MS = 3000; // Open time (ms) before closing solenoid
const unsigned long LINK_TIMEOUT_MS          = 500;  // Neutralize thrusters if Pi stops sending
const unsigned long SENSOR_PERIOD_MS         = 50;   // 20 Hz sensor & telemetry cycle

// BTS7960 PWM cap: 60% of 255 = ~153 in either direction
const int MAX_DUTY_PWM = 153;
const int MAX_CMD_NORM = 100;  // Expected Pi input range: -100..+100 per axis

// MPU-9250/6500 I2C address (AD0=LOW -> 0x68, AD0=HIGH -> 0x69)
// Connect MPU-9250/6500 to Arduino Mega I2C pins: SDA=20, SCL=21, VCC=5V (or 3.3V), GND=GND
const uint8_t MPU_ADDR = 0x68;

// ==========================================
// 2. PIN DEFINITIONS (MATCHED TO YOUR WIRING)
// ==========================================
// Thruster order: [0]=Left Surge, [1]=Right Surge, [2]=Front-Left Heave, [3]=Front-Right Heave
const uint8_t RPWM_PINS[4] = {2, 4, 6, 8};
const uint8_t LPWM_PINS[4] = {3, 5, 7, 9};
const uint8_t IS_PINS[4]   = {A0, A1, A2, A3}; // BTS7960 current-sense analog pins

const uint8_t PIN_SOLENOID_TRANSISTOR = 22; // Drives relay/transistor for 12V solenoid
const uint8_t PIN_LED_LIGHT           = 10; // PWM-capable pin for LED brightness

// Sensors
const uint8_t PIN_US_BOTTOM_TRIG = 24;
const uint8_t PIN_US_BOTTOM_ECHO = 25;
const uint8_t PIN_US_TOP_TRIG    = 26;
const uint8_t PIN_US_TOP_ECHO    = 27;
const uint8_t PIN_LEAK_SENSOR    = 28;
const uint8_t PIN_PRESSURE_ADC   = A4;
const uint8_t PIN_TEMP_WATER_ADC = A5;
const uint8_t PIN_TEMP_INNER_ADC = A6;

// ==========================================
// 3. SYSTEM & ACTUATOR STATE
// ==========================================
struct MotorCmd {
  int leftSurge  = 0; // -100..100
  int rightSurge = 0; // -100..100
  int frontLeft  = 0; // -100..100
  int frontRight = 0; // -100..100
};

enum FloatieState {
  FLOATIE_IDLE,
  FLOATIE_INFLATING,
  FLOATIE_DONE
};

MotorCmd cmdFromPi;
FloatieState floatieState    = FLOATIE_IDLE;
unsigned long floatieStartMs = 0;
unsigned long lastPiCmdMs    = 0;
unsigned long lastSensorMs   = 0;
uint8_t ledPwmValue          = 0;

bool imuPresent = false;
int rollDeg10   = 0; // Roll * 10 (degrees)
int pitchDeg10  = 0; // Pitch * 10 (degrees)

String piRxBuf = "";

int clampInt(int val, int low, int high) {
  if (val < low) return low;
  if (val > high) return high;
  return val;
}

int normToCappedPwm(int normVal) {
  int clampedNorm = clampInt(normVal, -MAX_CMD_NORM, MAX_CMD_NORM);
  long mag = (labs(clampedNorm) * MAX_DUTY_PWM) / MAX_CMD_NORM;
  return clampInt(static_cast<int>(mag), 0, MAX_DUTY_PWM);
}

void driveSingleBts7960(uint8_t rpwm, uint8_t lpwm, int normVal) {
  int duty = normToCappedPwm(normVal);
  if (normVal > 0) {
    analogWrite(rpwm, duty);
    analogWrite(lpwm, 0);
  } else if (normVal < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, duty);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

void stopAllThrusters() {
  for (int i = 0; i < 4; i++) {
    analogWrite(RPWM_PINS[i], 0);
    analogWrite(LPWM_PINS[i], 0);
  }
}

void applyThrusters(const MotorCmd& cmd, unsigned long now) {
  // Watchdog failsafe if Pi stops communicating
  if (now - lastPiCmdMs > LINK_TIMEOUT_MS) {
    stopAllThrusters();
    return;
  }

  driveSingleBts7960(RPWM_PINS[0], LPWM_PINS[0], cmd.leftSurge);
  driveSingleBts7960(RPWM_PINS[1], LPWM_PINS[1], cmd.rightSurge);
  driveSingleBts7960(RPWM_PINS[2], LPWM_PINS[2], cmd.frontLeft);
  driveSingleBts7960(RPWM_PINS[3], LPWM_PINS[3], cmd.frontRight);
}

void triggerEmergencyFloatie(unsigned long now) {
  if (floatieState == FLOATIE_IDLE) {
    floatieState = FLOATIE_INFLATING;
    floatieStartMs = now;
    digitalWrite(PIN_SOLENOID_TRANSISTOR, HIGH);
  }
}

void updateFloatieSolenoid(unsigned long now) {
  if (floatieState == FLOATIE_INFLATING) {
    if (now - floatieStartMs >= FLOATIE_OPEN_DURATION_MS) {
      digitalWrite(PIN_SOLENOID_TRANSISTOR, LOW);
      floatieState = FLOATIE_DONE;
    }
  }
}

// ==========================================
// 4. MPU-9250/6500 I2C HELPER (NON-BLOCKING)
// ==========================================
bool initMpu() {
  Wire.begin();
  Wire.setWireTimeout(3000, true); // Prevent I2C bus lockup if unplugged
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up MPU-9250/6500
  return (Wire.endTransmission() == 0);
}

void readMpuTilt() {
  if (!imuPresent) return;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    imuPresent = false;
    return;
  }
  uint8_t n = Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(6), static_cast<uint8_t>(true));
  if (n < 6) return;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  float roll  = atan2(static_cast<float>(ay), static_cast<float>(az)) * 180.0f / PI;
  float pitch = atan2(static_cast<float>(-ax), sqrt(static_cast<float>(ay) * ay + static_cast<float>(az) * az)) * 180.0f / PI;
  rollDeg10   = static_cast<int>(roll * 10.0f);
  pitchDeg10  = static_cast<int>(pitch * 10.0f);
}

// ==========================================
// 5. PI SERIAL PROTOCOL
// ==========================================
void handlePiLine(const String& line, unsigned long now) {
  // Format: CMD,leftSurge,rightSurge,frontLeft,frontRight[,ledPwm[,emgTrigger(0/1)]]
  if (line.startsWith("CMD,")) {
    int parts[6] = {0};
    int startIdx = 4;
    int count = 0;

    while (count < 6) {
      int commaIdx = line.indexOf(',', startIdx);
      if (commaIdx == -1) {
        parts[count++] = line.substring(startIdx).toInt();
        break;
      }
      parts[count++] = line.substring(startIdx, commaIdx).toInt();
      startIdx = commaIdx + 1;
    }

    if (count >= 4) {
      cmdFromPi.leftSurge  = clampInt(parts[0], -100, 100);
      cmdFromPi.rightSurge = clampInt(parts[1], -100, 100);
      cmdFromPi.frontLeft  = clampInt(parts[2], -100, 100);
      cmdFromPi.frontRight = clampInt(parts[3], -100, 100);
      if (count >= 5) {
        ledPwmValue = static_cast<uint8_t>(clampInt(parts[4], 0, 255));
        analogWrite(PIN_LED_LIGHT, ledPwmValue);
      }
      if (count >= 6 && parts[5] == 1) {
        triggerEmergencyFloatie(now);
      }
      lastPiCmdMs = now;
    }
  } else if (line == "EMG") {
    triggerEmergencyFloatie(now);
    lastPiCmdMs = now;
  } else if (line == "RST_EMG") {
    digitalWrite(PIN_SOLENOID_TRANSISTOR, LOW);
    floatieState = FLOATIE_IDLE;
    lastPiCmdMs = now;
  } else if (line == "PING") {
    Serial.println("PONG");
    lastPiCmdMs = now;
  }
}

void pollPiSerial(unsigned long now) {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      piRxBuf.trim();
      if (piRxBuf.length() > 0) {
        handlePiLine(piRxBuf, now);
      }
      piRxBuf = "";
    } else if (c != '\r') {
      if (piRxBuf.length() < 96) {
        piRxBuf += c;
      } else {
        piRxBuf = "";
      }
    }
  }
}

void setup() {
  Serial.begin(BAUD_PI);

  for (int i = 0; i < 4; i++) {
    pinMode(RPWM_PINS[i], OUTPUT);
    pinMode(LPWM_PINS[i], OUTPUT);
    pinMode(IS_PINS[i], INPUT);
  }

  pinMode(PIN_SOLENOID_TRANSISTOR, OUTPUT);
  digitalWrite(PIN_SOLENOID_TRANSISTOR, LOW);

  pinMode(PIN_LED_LIGHT, OUTPUT);
  analogWrite(PIN_LED_LIGHT, 0);

  pinMode(PIN_US_BOTTOM_TRIG, OUTPUT);
  pinMode(PIN_US_BOTTOM_ECHO, INPUT);
  pinMode(PIN_US_TOP_TRIG, OUTPUT);
  pinMode(PIN_US_TOP_ECHO, INPUT);
  pinMode(PIN_LEAK_SENSOR, INPUT);

  imuPresent = initMpu();

  stopAllThrusters();
  lastPiCmdMs = millis();
  lastSensorMs = millis();
}

void loop() {
  unsigned long now = millis();

  pollPiSerial(now);
  updateFloatieSolenoid(now);

  // Check leak sensor locally on Mega for fast emergency floatie actuation
  bool leakDetected = (digitalRead(PIN_LEAK_SENSOR) == HIGH);
  if (leakDetected) {
    triggerEmergencyFloatie(now);
  }

  applyThrusters(cmdFromPi, now);

  if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = now;
    readMpuTilt();

    int pressureRaw  = analogRead(PIN_PRESSURE_ADC);
    int tempWaterRaw = analogRead(PIN_TEMP_WATER_ADC);
    int tempInnerRaw = analogRead(PIN_TEMP_INNER_ADC);
    int is0          = analogRead(IS_PINS[0]);

    // TLM,now,leak,floatieState,pressureRaw,tempWaterRaw,tempInnerRaw,is0,imuOk,roll_d10,pitch_d10
    Serial.print("TLM,");
    Serial.print(now);
    Serial.print(",");
    Serial.print(leakDetected ? 1 : 0);
    Serial.print(",");
    Serial.print(static_cast<int>(floatieState));
    Serial.print(",");
    Serial.print(pressureRaw);
    Serial.print(",");
    Serial.print(tempWaterRaw);
    Serial.print(",");
    Serial.print(tempInnerRaw);
    Serial.print(",");
    Serial.print(is0);
    Serial.print(",");
    Serial.print(imuPresent ? 1 : 0);
    Serial.print(",");
    Serial.print(rollDeg10);
    Serial.print(",");
    Serial.println(pitchDeg10);
  }
}
