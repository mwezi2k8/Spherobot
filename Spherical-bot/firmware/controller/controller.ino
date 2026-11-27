/*
  ThetaRoll controller - XIAO ESP32-C3 (Arduino IDE, Espressif ESP32 core)

  Fixed and completed with help from AI from my first version. The pins match
  the controller wiring, but this exact file has not been run on the hardware yet.

  Reads two joysticks (throttle + steering), filters them, and sends a
  ControlPacket over UDP to the bot about 50 times a second. The bot runs its
  own WiFi hotspot at 192.168.4.1.

  Buttons (to GND, internal pull-ups)
  - ARM        D2   toggle armed / disarmed
  - KILL       D3   instant disarm
  - PRECISION  D4   toggle slow mode
  - CAL        D5   re-centre the joysticks (keep them still)
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// must match receiver.ino
const char* WIFI_SSID     = "ThetaRoll";
const char* WIFI_PASSWORD = "ThetaRoll123";
const IPAddress BOT_IP(192, 168, 4, 1);
const uint16_t BOT_PORT   = 4210;

const int THROTTLE_PIN     = A0;
const int STEERING_PIN     = A1;
const int ARM_BUTTON       = D2;
const int KILL_BUTTON      = D3;
const int PRECISION_BUTTON = D4;
const int CAL_BUTTON       = D5;

const int   ADC_MAXIMUM    = 4095;   // 12-bit ADC
const int   DEAD_ZONE      = 120;    // ignore small stick noise around centre
const int   COMMAND_MAX    = 1000;   // commands go from -1000 to 1000
const float FILTER_ALPHA   = 0.25f;  // lower = smoother but slower
const float RESPONSE_CURVE = 1.6f;   // >1 = finer control near centre

const int NORMAL_MAX_OUTPUT    = 1000;
const int PRECISION_MAX_OUTPUT = 500;

const unsigned long CONTROL_INTERVAL = 20;     // ms between packets
const unsigned long BUTTON_DEBOUNCE  = 250;    // ms
const unsigned long WIFI_TIMEOUT     = 10000;  // ms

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

int throttleCenter = 2048;
int steeringCenter = 2048;
float throttleFiltered = 0;
float steeringFiltered = 0;
bool robotArmed = false;
bool precisionMode = false;
uint16_t packetSequence = 0;

unsigned long lastControlSend = 0;
unsigned long lastArmPress = 0;
unsigned long lastKillPress = 0;
unsigned long lastPrecisionPress = 0;
unsigned long lastCalPress = 0;

uint16_t calculateChecksum(ControlPacket packet) {
  packet.checksum = 0;
  const uint8_t* data = (const uint8_t*)&packet;
  uint16_t sum = 0;
  for (size_t i = 0; i < sizeof(ControlPacket); i++) sum += data[i];
  return sum;
}

// raw ADC -> -COMMAND_MAX .. COMMAND_MAX with dead zone and response curve
int convertJoystick(int raw, int center) {
  int difference = raw - center;
  if (abs(difference) <= DEAD_ZONE) return 0;

  int range = (difference > 0) ? (ADC_MAXIMUM - center) : center;
  if (range - DEAD_ZONE <= 0) return 0;

  float normalized = (float)(abs(difference) - DEAD_ZONE) / (float)(range - DEAD_ZONE);
  normalized = constrain(normalized, 0.0f, 1.0f);
  int value = (int)(pow(normalized, RESPONSE_CURVE) * COMMAND_MAX);
  return (difference > 0) ? value : -value;
}

float filterInput(float oldValue, float newValue) {
  return oldValue + FILTER_ALPHA * (newValue - oldValue);
}

void calibrateJoysticks() {
  Serial.println();
  Serial.println("JOYSTICK CALIBRATION - keep both joysticks centred, don't touch them");
  delay(2000);

  long throttleTotal = 0, steeringTotal = 0;
  const int samples = 200;
  for (int i = 0; i < samples; i++) {
    throttleTotal += analogRead(THROTTLE_PIN);
    steeringTotal += analogRead(STEERING_PIN);
    delay(5);
  }
  throttleCenter = throttleTotal / samples;
  steeringCenter = steeringTotal / samples;
  throttleFiltered = 0;
  steeringFiltered = 0;

  Serial.print("Throttle centre = "); Serial.println(throttleCenter);
  Serial.print("Steering centre = "); Serial.println(steeringCenter);
  Serial.println("Calibration complete.");
}

ControlPacket createPacket() {
  float throttle = convertJoystick(analogRead(THROTTLE_PIN), throttleCenter);
  float steering = convertJoystick(analogRead(STEERING_PIN), steeringCenter);
  throttleFiltered = filterInput(throttleFiltered, throttle);
  steeringFiltered = filterInput(steeringFiltered, steering);

  if (!robotArmed) {
    throttleFiltered = 0;
    steeringFiltered = 0;
  }

  int maximumOutput = precisionMode ? PRECISION_MAX_OUTPUT : NORMAL_MAX_OUTPUT;
  throttleFiltered = constrain(throttleFiltered, -maximumOutput, maximumOutput);
  steeringFiltered = constrain(steeringFiltered, -maximumOutput, maximumOutput);

  ControlPacket packet;
  packet.header    = 0xAA55;
  packet.throttle  = (int16_t)throttleFiltered;
  packet.steering  = (int16_t)steeringFiltered;
  packet.armed     = robotArmed ? 1 : 0;
  packet.precision = precisionMode ? 1 : 0;
  packet.sequence  = packetSequence++;
  packet.timestamp = millis();
  packet.checksum  = calculateChecksum(packet);
  return packet;
}

void sendControlPacket() {
  ControlPacket packet = createPacket();
  udp.beginPacket(BOT_IP, BOT_PORT);
  udp.write((const uint8_t*)&packet, sizeof(packet));
  udp.endPacket();
}

void connectWifi() {
  Serial.println();
  Serial.println("Connecting to robot...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected, controller IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi connection FAILED, will retry.");
  }
}

bool pressed(int pin, unsigned long& lastPress) {
  if (digitalRead(pin) == LOW && millis() - lastPress > BUTTON_DEBOUNCE) {
    lastPress = millis();
    return true;
  }
  return false;
}

void handleButtons() {
  if (pressed(ARM_BUTTON, lastArmPress)) {
    robotArmed = !robotArmed;
    Serial.println(robotArmed ? "ROBOT ARMED" : "ROBOT DISARMED");
  }
  if (pressed(KILL_BUTTON, lastKillPress)) {
    robotArmed = false;
    throttleFiltered = 0;
    steeringFiltered = 0;
    Serial.println("EMERGENCY KILL");
  }
  if (pressed(PRECISION_BUTTON, lastPrecisionPress)) {
    precisionMode = !precisionMode;
    Serial.println(precisionMode ? "Precision mode: ON" : "Precision mode: OFF");
  }
  if (pressed(CAL_BUTTON, lastCalPress)) {
    robotArmed = false;
    calibrateJoysticks();
  }
}

void printJoystickValues() {
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < 250) return;
  lastPrint = millis();

  int throttleRaw = analogRead(THROTTLE_PIN);
  int steeringRaw = analogRead(STEERING_PIN);
  Serial.print("Throttle raw: "); Serial.print(throttleRaw);
  Serial.print(" | cmd: ");       Serial.print(convertJoystick(throttleRaw, throttleCenter));
  Serial.print(" || Steering raw: "); Serial.print(steeringRaw);
  Serial.print(" | cmd: ");       Serial.print(convertJoystick(steeringRaw, steeringCenter));
  Serial.print(" | armed: ");     Serial.println(robotArmed ? "yes" : "no");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println();
  Serial.println("THETAROLL CONTROLLER V2 (XIAO ESP32-C3)");

  pinMode(ARM_BUTTON, INPUT_PULLUP);
  pinMode(KILL_BUTTON, INPUT_PULLUP);
  pinMode(PRECISION_BUTTON, INPUT_PULLUP);
  pinMode(CAL_BUTTON, INPUT_PULLUP);
  analogReadResolution(12);

  connectWifi();
  udp.begin(4211);
  calibrateJoysticks();
  Serial.println("CONTROLLER READY.");
}

void loop() {
  handleButtons();

  if (millis() - lastControlSend >= CONTROL_INTERVAL) {
    lastControlSend = millis();
    if (WiFi.status() == WL_CONNECTED) {
      sendControlPacket();
    } else {
      robotArmed = false;   // never stay armed without a link
      Serial.println("WiFi lost!");
      connectWifi();
    }
  }

  printJoystickValues();
  delay(1);
}
