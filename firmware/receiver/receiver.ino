/*
  ThetaRoll bot receiver - XIAO ESP32-C3 (Arduino IDE, Espressif ESP32 core)

  Fixed and completed with help from AI from my first version. This exact file
  has not been run on the hardware yet, so test it with the wheels off the ground.

  The bot makes its own WiFi hotspot (192.168.4.1) and listens for the
  controller's ControlPacket on UDP port 4210. Throttle + steering are mixed
  into left / right motor speeds, ramped so the sphere doesn't jerk, and the
  motors stop if no valid packet arrives for FAILSAFE_TIME ms.

  Pins (changed from my first version: A0 and D0 are the same pin on the XIAO,
  so the battery sense and a motor input were clashing)
    Left motor  IN1 / IN2   D1 / D2
    Right motor IN1 / IN2   D3 / D10
    Left encoder  A / B     D4 / D5
    Right encoder A / B     D6 / D7
    Battery sense           A0 (D0), through a 100k / 33k divider
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// must match controller.ino
const char* WIFI_SSID     = "ThetaRoll";
const char* WIFI_PASSWORD = "ThetaRoll123";
const uint16_t UDP_PORT   = 4210;

const int LEFT_IN1  = D1;
const int LEFT_IN2  = D2;
const int RIGHT_IN1 = D3;
const int RIGHT_IN2 = D10;

const int LEFT_ENCODER_A  = D4;
const int LEFT_ENCODER_B  = D5;
const int RIGHT_ENCODER_A = D6;
const int RIGHT_ENCODER_B = D7;

const int BATTERY_ADC_PIN = A0;
const float R_TOP    = 100000.0;
const float R_BOTTOM = 33000.0;
const float LOW_BATTERY_V = 6.8;   // 2S pack

const int PWM_MAX = 255;
bool LEFT_MOTOR_REVERSED  = false;
bool RIGHT_MOTOR_REVERSED = true;
int NORMAL_MAX_PWM    = 255;
int PRECISION_MAX_PWM = 130;

const int ACCELERATION_STEP = 5;     // PWM change per ramp tick when speeding up
const int DECELERATION_STEP = 8;     // and when slowing down
const unsigned long RAMP_INTERVAL = 10;    // ms between ramp ticks
const unsigned long FAILSAFE_TIME = 300;   // ms without a packet -> stop

// set this to your encoder's counts per wheel revolution (from the motor's datasheet)
float ENCODER_COUNTS_PER_REV = 1.0;
const float WHEEL_DIAMETER_MM = 43.0;
const float WHEEL_CIRCUMFERENCE_MM = WHEEL_DIAMETER_MM * PI;

struct __attribute__((packed)) ControlPacket {
  uint16_t header;     // 0xAA55
  int16_t  throttle;   // -1000 .. 1000
  int16_t  steering;   // -1000 .. 1000
  uint8_t  armed;
  uint8_t  precision;
  uint16_t sequence;
  uint32_t timestamp;
  uint16_t checksum;
};

WiFiUDP udp;
ControlPacket receivedPacket = {};

volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;
long previousLeftEncoder = 0;
long previousRightEncoder = 0;
unsigned long previousEncoderTime = 0;
float leftRPM = 0;
float rightRPM = 0;

bool robotArmed = false;
bool precisionMode = false;
unsigned long lastPacketTime = 0;
uint16_t lastSequence = 0;

int currentLeftPWM = 0, currentRightPWM = 0;
int targetLeftPWM = 0,  targetRightPWM = 0;

uint16_t calculateChecksum(ControlPacket packet) {
  packet.checksum = 0;
  const uint8_t* data = (const uint8_t*)&packet;
  uint16_t sum = 0;
  for (size_t i = 0; i < sizeof(ControlPacket); i++) sum += data[i];
  return sum;
}

void IRAM_ATTR leftEncoderISR() {
  if (digitalRead(LEFT_ENCODER_A) == digitalRead(LEFT_ENCODER_B)) leftEncoderCount++;
  else leftEncoderCount--;
}

void IRAM_ATTR rightEncoderISR() {
  if (digitalRead(RIGHT_ENCODER_A) == digitalRead(RIGHT_ENCODER_B)) rightEncoderCount++;
  else rightEncoderCount--;
}

void setMotorRaw(int pin1, int pin2, int speed) {
  speed = constrain(speed, -PWM_MAX, PWM_MAX);
  if (speed > 0)      { analogWrite(pin1, speed); analogWrite(pin2, 0); }
  else if (speed < 0) { analogWrite(pin1, 0);     analogWrite(pin2, -speed); }
  else                { analogWrite(pin1, 0);     analogWrite(pin2, 0); }
}

void setLeftMotor(int speed)  { setMotorRaw(LEFT_IN1,  LEFT_IN2,  LEFT_MOTOR_REVERSED  ? -speed : speed); }
void setRightMotor(int speed) { setMotorRaw(RIGHT_IN1, RIGHT_IN2, RIGHT_MOTOR_REVERSED ? -speed : speed); }

void stopMotors() {
  currentLeftPWM = currentRightPWM = 0;
  targetLeftPWM = targetRightPWM = 0;
  setLeftMotor(0);
  setRightMotor(0);
}

// differential mix: left = throttle + steering, right = throttle - steering
void calculateMotorTargets(int throttle, int steering) {
  int left  = constrain(throttle + steering, -1000, 1000);
  int right = constrain(throttle - steering, -1000, 1000);
  int maxPWM = precisionMode ? PRECISION_MAX_PWM : NORMAL_MAX_PWM;
  targetLeftPWM  = map(left,  -1000, 1000, -maxPWM, maxPWM);
  targetRightPWM = map(right, -1000, 1000, -maxPWM, maxPWM);
}

int rampMotor(int current, int target) {
  int step = (abs(target) > abs(current)) ? ACCELERATION_STEP : DECELERATION_STEP;
  int difference = target - current;
  if (difference > step)       current += step;
  else if (difference < -step) current -= step;
  else                         current = target;
  return current;
}

void updateMotorRamp() {
  static unsigned long lastRamp = 0;
  if (millis() - lastRamp < RAMP_INTERVAL) return;
  lastRamp = millis();
  currentLeftPWM  = rampMotor(currentLeftPWM,  targetLeftPWM);
  currentRightPWM = rampMotor(currentRightPWM, targetRightPWM);
  setLeftMotor(currentLeftPWM);
  setRightMotor(currentRightPWM);
}

bool validatePacket(ControlPacket& packet) {
  if (packet.header != 0xAA55) return false;
  return packet.checksum == calculateChecksum(packet);
}

void receivePacket() {
  int packetSize;
  while ((packetSize = udp.parsePacket()) > 0) {
    if (packetSize != (int)sizeof(ControlPacket)) {
      udp.flush();
      continue;
    }
    ControlPacket packet;
    udp.read((uint8_t*)&packet, sizeof(packet));
    if (!validatePacket(packet)) {
      Serial.println("Invalid packet.");
      continue;
    }

    receivedPacket = packet;
    lastPacketTime = millis();
    lastSequence = packet.sequence;
    robotArmed = packet.armed;
    precisionMode = packet.precision;

    if (!robotArmed) {
      targetLeftPWM = 0;
      targetRightPWM = 0;
    } else {
      calculateMotorTargets(packet.throttle, packet.steering);
    }
  }
}

void checkFailsafe() {
  if (millis() - lastPacketTime > FAILSAFE_TIME) {
    if (robotArmed) Serial.println("COMMUNICATION LOST");
    robotArmed = false;
    stopMotors();
  }
}

void calculateEncoderRPM() {
  unsigned long now = millis();
  unsigned long elapsed = now - previousEncoderTime;
  if (elapsed < 100) return;

  noInterrupts();
  long currentLeft = leftEncoderCount;
  long currentRight = rightEncoderCount;
  interrupts();

  float leftCountsPerSecond  = (float)(currentLeft  - previousLeftEncoder)  / elapsed * 1000.0;
  float rightCountsPerSecond = (float)(currentRight - previousRightEncoder) / elapsed * 1000.0;
  if (ENCODER_COUNTS_PER_REV > 0) {
    leftRPM  = leftCountsPerSecond  / ENCODER_COUNTS_PER_REV * 60.0;
    rightRPM = rightCountsPerSecond / ENCODER_COUNTS_PER_REV * 60.0;
  }
  previousLeftEncoder = currentLeft;
  previousRightEncoder = currentRight;
  previousEncoderTime = now;
}

float getLeftDistanceMM()  { return (float)leftEncoderCount  / ENCODER_COUNTS_PER_REV * WHEEL_CIRCUMFERENCE_MM; }
float getRightDistanceMM() { return (float)rightEncoderCount / ENCODER_COUNTS_PER_REV * WHEEL_CIRCUMFERENCE_MM; }

float readBatteryVoltage() {
  float adcVoltage = analogReadMilliVolts(BATTERY_ADC_PIN) / 1000.0;
  return adcVoltage * (R_TOP + R_BOTTOM) / R_BOTTOM;
}

void checkBattery() {
  static unsigned long lastBatteryCheck = 0;
  if (millis() - lastBatteryCheck < 1000) return;
  lastBatteryCheck = millis();

  float voltage = readBatteryVoltage();
  Serial.print("Battery: "); Serial.print(voltage, 2); Serial.println(" V");
  if (voltage < LOW_BATTERY_V) Serial.println("WARNING: LOW BATTERY");
}

void printStatus() {
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus < 500) return;
  lastStatus = millis();

  Serial.println("---------------------");
  Serial.print("ARMED: ");      Serial.println(robotArmed ? "YES" : "NO");
  Serial.print("PRECISION: ");  Serial.println(precisionMode ? "YES" : "NO");
  Serial.print("Throttle: ");   Serial.println(receivedPacket.throttle);
  Serial.print("Steering: ");   Serial.println(receivedPacket.steering);
  Serial.print("Left PWM: ");   Serial.print(currentLeftPWM);
  Serial.print("  Right PWM: "); Serial.println(currentRightPWM);
  Serial.print("Left RPM: ");   Serial.print(leftRPM, 1);
  Serial.print("  Right RPM: "); Serial.println(rightRPM, 1);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("THETAROLL BOT RECEIVER (XIAO ESP32-C3)");

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  stopMotors();

  pinMode(LEFT_ENCODER_A, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A), rightEncoderISR, CHANGE);

  analogReadResolution(12);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Hotspot ready at ");
  Serial.println(WiFi.softAPIP());   // 192.168.4.1
  udp.begin(UDP_PORT);
}

void loop() {
  receivePacket();
  checkFailsafe();
  updateMotorRamp();
  calculateEncoderRPM();
  checkBattery();
  printStatus();
}
