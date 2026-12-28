#include <LiquidCrystal.h>
#include <Wire.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Ramp sequence: climb, overrun 1.65 s, hold 4 s at the top, turn 360 degrees.
// The tilt on the LCD is measured from the accelerometer every 50 ms; no angle
// is written into the source as a constant.
//
// Pin map
//   LCD1602 keypad shield : RS=D8, EN=D9, D4..D7 = D4,D5,D6,D7
//   L298N left  channel   : ENA=D3 (PWM), IN1=A1, IN2=A2
//   L298N right channel   : ENB=D11 (PWM), IN3=A3, IN4=D1
//   MPU-6050              : SDA=A4, SCL=A5, AD0 to GND, address 0x68
//   D1 is the TX line, so this sketch must not open the serial port.
// ---------------------------------------------------------------------------

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const uint8_t PIN_ENA = 3;
const uint8_t PIN_IN1 = A1;
const uint8_t PIN_IN2 = A2;
const uint8_t PIN_ENB = 11;
const uint8_t PIN_IN3 = A3;
const uint8_t PIN_IN4 = 1;
const int MPU_ADDRESS = 0x68;

const int CLIMB_SPEED_LEFT = 200;
const int CLIMB_SPEED_RIGHT = 150;
const int TURN_SPEED_LEFT = -255;
const int TURN_SPEED_RIGHT = 100;

const float CLIMB_THRESHOLD_DEG = 15.0;
const uint8_t CLIMB_CONFIRM_SAMPLES = 3;
const uint8_t STARTUP_SKIP_SAMPLES = 8;
const unsigned long CLIMB_OVERRUN_MS = 1650;
const unsigned long TOP_HOLD_MS = 4000;
const float TURN_TARGET_DEG = 360.0;
const unsigned long TURN_TIMEOUT_MS = 10000;
const unsigned long CLIMB_TIMEOUT_MS = 30000;
const unsigned long IMU_PERIOD_MS = 50;
const unsigned long DISPLAY_PERIOD_MS = 250;
const uint8_t GYRO_CALIBRATION_SAMPLES = 20;
const float GYRO_CALIBRATION_MAX_RATE = 10.0;

enum SysState {
  STATE_CLIMB,
  STATE_CLIMB_OVERRUN,
  STATE_HOLD,
  STATE_TURN,
  STATE_DONE,
  STATE_FAULT
};

SysState sysState = STATE_CLIMB;

float tiltDeg = 0.0;
float tiltMagnitude = 0.0;
float peakTiltDeg = 0.0;
float gyroRateZ = 0.0;
float gyroBiasZ = 0.0;
float turnDeg = 0.0;

uint8_t confirmCount = 0;
unsigned long sampleCount = 0;
unsigned long lastSampleMs = 0;
unsigned long lastDisplayMs = 0;
unsigned long stateStartMs = 0;

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool imuBegin() {
  Wire.begin();
  delay(100);
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDRESS, 1, true) != 1) return false;
  if (Wire.read() != 0x68) return false;
  writeRegister(0x6B, 0x00);
  delay(10);
  writeRegister(0x1C, 0x00);
  delay(10);
  writeRegister(0x1B, 0x00);
  delay(10);
  return true;
}

bool imuRead() {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDRESS, 14, true) != 14) return false;

  uint8_t axHigh = Wire.read();
  uint8_t axLow = Wire.read();
  Wire.read();
  Wire.read();
  uint8_t azHigh = Wire.read();
  uint8_t azLow = Wire.read();
  for (uint8_t i = 0; i < 6; i++) Wire.read();
  uint8_t gzHigh = Wire.read();
  uint8_t gzLow = Wire.read();

  int16_t axRaw = (int16_t)((axHigh << 8) | axLow);
  int16_t azRaw = (int16_t)((azHigh << 8) | azLow);
  int16_t gzRaw = (int16_t)((gzHigh << 8) | gzLow);

  float axG = axRaw / 16384.0;
  float azG = azRaw / 16384.0;

  tiltDeg = atan2(axG, azG) * 180.0 / PI;
  tiltMagnitude = fabs(tiltDeg);
  gyroRateZ = gzRaw / 131.0;
  return true;
}

float calibrateGyroBias() {
  float sum = 0.0;
  uint8_t used = 0;
  for (uint8_t i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    delay(IMU_PERIOD_MS);
    if (!imuRead()) continue;
    if (fabs(gyroRateZ) > GYRO_CALIBRATION_MAX_RATE) continue;
    sum += gyroRateZ;
    used++;
  }
  if (used == 0) return 0.0;
  return sum / used;
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (leftSpeed > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
    analogWrite(PIN_ENA, leftSpeed);
  } else if (leftSpeed < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
    analogWrite(PIN_ENA, -leftSpeed);
  } else {
    analogWrite(PIN_ENA, 0);
  }
  if (rightSpeed > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
    analogWrite(PIN_ENB, rightSpeed);
  } else if (rightSpeed < 0) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
    analogWrite(PIN_ENB, -rightSpeed);
  } else {
    analogWrite(PIN_ENB, 0);
  }
}

void clearRow(uint8_t row) {
  lcd.setCursor(0, row);
  for (uint8_t i = 0; i < 16; i++) lcd.print(' ');
}

void printSecondsLeft(unsigned long totalMs, unsigned long elapsedMs) {
  long left = (long)(totalMs - elapsedMs);
  if (left < 0) left = 0;
  lcd.print(left / 1000.0, 1);
  lcd.print('s');
}

void refreshDisplay(unsigned long now) {
  if (now - lastDisplayMs < DISPLAY_PERIOD_MS) return;
  lastDisplayMs = now;

  clearRow(0);
  lcd.setCursor(0, 0);
  if (sysState == STATE_TURN) {
    lcd.print("Turn ");
    lcd.print(turnDeg, 0);
    lcd.print((char)223);
  } else if (sysState == STATE_HOLD || sysState == STATE_DONE) {
    lcd.print("Peak ");
    lcd.print(peakTiltDeg, 1);
    lcd.print((char)223);
  } else if (sysState == STATE_FAULT) {
    lcd.print("Sensors?");
  } else {
    lcd.print("Angle ");
    lcd.print(tiltMagnitude, 1);
    lcd.print((char)223);
  }

  clearRow(1);
  lcd.setCursor(0, 1);
  switch (sysState) {
    case STATE_CLIMB:
      lcd.print("Climbing");
      break;
    case STATE_CLIMB_OVERRUN:
      lcd.print("Climb ");
      printSecondsLeft(CLIMB_OVERRUN_MS, now - stateStartMs);
      break;
    case STATE_HOLD:
      lcd.print("Hold ");
      printSecondsLeft(TOP_HOLD_MS, now - stateStartMs);
      break;
    case STATE_TURN:
      lcd.print("Target 360");
      break;
    case STATE_DONE:
      lcd.print("Finished");
      break;
    default:
      lcd.print("IMU fault");
      break;
  }
}

void setup() {
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  setMotors(0, 0);

  lcd.begin(16, 2);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ramp sequence");
  lcd.setCursor(0, 1);
  lcd.print("Keep still 1s");
  delay(600);

  if (!imuBegin()) {
    sysState = STATE_FAULT;
    setMotors(0, 0);
    return;
  }
  gyroBiasZ = calibrateGyroBias();

  lcd.clear();
  lastSampleMs = millis();
  lastDisplayMs = millis();
  stateStartMs = millis();
}

void loop() {
  unsigned long now = millis();

  if (sysState == STATE_FAULT) {
    setMotors(0, 0);
    refreshDisplay(now);
    return;
  }

  if (now - lastSampleMs >= IMU_PERIOD_MS) {
    float dt = (now - lastSampleMs) / 1000.0;
    lastSampleMs = now;
    if (imuRead()) {
      sampleCount++;
      if (sysState == STATE_TURN) turnDeg += (gyroRateZ - gyroBiasZ) * dt;
      if (sysState == STATE_CLIMB || sysState == STATE_CLIMB_OVERRUN) {
        if (tiltMagnitude > peakTiltDeg) peakTiltDeg = tiltMagnitude;
      }
    }
  }

  switch (sysState) {
    case STATE_CLIMB:
      setMotors(CLIMB_SPEED_LEFT, CLIMB_SPEED_RIGHT);
      if (now - stateStartMs > CLIMB_TIMEOUT_MS) {
        setMotors(0, 0);
        sysState = STATE_FAULT;
        break;
      }
      if (sampleCount <= STARTUP_SKIP_SAMPLES) break;
      if (tiltMagnitude > CLIMB_THRESHOLD_DEG) {
        confirmCount++;
        if (confirmCount >= CLIMB_CONFIRM_SAMPLES) {
          sysState = STATE_CLIMB_OVERRUN;
          stateStartMs = now;
        }
      } else {
        confirmCount = 0;
      }
      break;

    case STATE_CLIMB_OVERRUN:
      setMotors(CLIMB_SPEED_LEFT, CLIMB_SPEED_RIGHT);
      if (now - stateStartMs >= CLIMB_OVERRUN_MS) {
        setMotors(0, 0);
        sysState = STATE_HOLD;
        stateStartMs = now;
      }
      break;

    case STATE_HOLD:
      setMotors(0, 0);
      if (now - stateStartMs >= TOP_HOLD_MS) {
        turnDeg = 0.0;
        sysState = STATE_TURN;
        stateStartMs = now;
      }
      break;

    case STATE_TURN:
      setMotors(TURN_SPEED_LEFT, TURN_SPEED_RIGHT);
      if (turnDeg >= TURN_TARGET_DEG || (now - stateStartMs) >= TURN_TIMEOUT_MS) {
        setMotors(0, 0);
        sysState = STATE_DONE;
      }
      break;

    case STATE_DONE:
    default:
      setMotors(0, 0);
      break;
  }

  refreshDisplay(now);
}