#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>
#include <WiFi.h>
#include <esp_now.h>
#include "esp_wifi.h"

#define MUX_I2C_ADDR    0x70  
#define SERVO_CH        0     
#define IMU_CH          1     

#define TRIG_PIN     5      
#define ECHO_PIN     18     
#define BUZZER_PIN   13     
#define OBSTACLE_CM  20

#define SERVO_FREQ   50
#define SERVOMIN_US  500
#define SERVOMAX_US  2500

uint8_t remoteMAC[] = {0xC0, 0xCD, 0xD6, 0xCE, 0x4C, 0xE8};

struct __attribute__((packed)) JoystickData {
  int x1; int y1; int x2; int y2;
  int activeMode; 
};
JoystickData incomingData;

struct __attribute__((packed)) SensorData {
  float ax, ay, az;
  float gx, gy, gz;
  float temp;
  float distance;
  int calibrationStatus;
};
SensorData outgoingSensors;

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);
Adafruit_MPU6050 mpu;

int leg[4][3] = {{0, 1, 2}, {3, 4, 5}, {6, 7, 8}, {9, 10, 11}};

#define HIP_NEUTRAL    90
#define FEMUR_NEUTRAL  90
#define TIBIA_NEUTRAL  90
#define HIP_SWING      28
#define FEMUR_LIFT     40
#define TIBIA_LIFT     30

int joy1X = 512; int joy1Y = 512;
int joy2X = 512; int joy2Y = 512;
int stepDelay = 14; int bodyHeight = 0;
bool obstacleDetected = false;
unsigned long lastTelemetryTx = 0;

float ax_offset = 0, ay_offset = 0;

void setI2CChannel(uint8_t channel) {
  if (channel > 7) return;
  Wire.beginTransmission(MUX_I2C_ADDR); Wire.write(1 << channel); Wire.endTransmission();
}

void onDataRecv(const esp_now_recv_info_t * recvInfo, const uint8_t *incomingBytes, int len) {
  if (len == sizeof(incomingData)) {
    memcpy(&incomingData, incomingBytes, sizeof(incomingData));
    joy1X = map(incomingData.x1, 0, 4095, 0, 1023); joy1Y = map(incomingData.y1, 0, 4095, 0, 1023);
    joy2X = map(incomingData.x2, 0, 4095, 0, 1023); joy2Y = map(incomingData.y2, 0, 4095, 0, 1023);
  }
}

uint16_t angleToPulse(float angle) {
  float pulse_us = map(angle, 0, 180, SERVOMIN_US, SERVOMAX_US);
  return (uint16_t)(pulse_us / ((1000000.0 / SERVO_FREQ) / 4096.0));
}

void setServo(uint8_t ch, float angle) {
  angle = constrain(angle, 0, 180); setI2CChannel(SERVO_CH);
  pca.setPWM(ch, 0, angleToPulse(angle));
}

void setLeg(int l, float hip, float femur, float tibia) {
  setServo(leg[l][0], hip); setServo(leg[l][1], femur); setServo(leg[l][2], tibia);
}

void allNeutral() {
  for (int i = 0; i < 4; i++) setLeg(i, HIP_NEUTRAL, FEMUR_NEUTRAL + bodyHeight, TIBIA_NEUTRAL);
}

void applyIMUBalance() {
  float roll  = (atan2(outgoingSensors.ay - ay_offset, outgoingSensors.az) * 180.0) / M_PI;
  float pitch = (atan2(-(outgoingSensors.ax - ax_offset), sqrt(outgoingSensors.ay * outgoingSensors.ay + outgoingSensors.az * outgoingSensors.az)) * 180.0) / M_PI;
  pitch = constrain(pitch, -15.0, 15.0); roll = constrain(roll, -15.0, 15.0);

  setLeg(0, HIP_NEUTRAL, FEMUR_NEUTRAL + bodyHeight + (-pitch + roll), TIBIA_NEUTRAL);
  setLeg(1, HIP_NEUTRAL, FEMUR_NEUTRAL + bodyHeight + (-pitch - roll), TIBIA_NEUTRAL);
  setLeg(2, HIP_NEUTRAL, FEMUR_NEUTRAL + bodyHeight + (pitch + roll), TIBIA_NEUTRAL);
  setLeg(3, HIP_NEUTRAL, FEMUR_NEUTRAL + bodyHeight + (pitch - roll), TIBIA_NEUTRAL);
}

void runAutoCalibration() {
  float ax_sum = 0, ay_sum = 0; int samples = 50; allNeutral();
  for (int i = 0; i < samples; i++) {
    setI2CChannel(IMU_CH); sensors_event_t a, g, temp; mpu.getEvent(&a, &g, &temp);
    ax_sum += a.acceleration.x; ay_sum += a.acceleration.y;
    outgoingSensors.calibrationStatus = map(i, 0, samples - 1, 0, 100);
    if (millis() - lastTelemetryTx > 60) {
      esp_now_send(remoteMAC, (uint8_t *) &outgoingSensors, sizeof(outgoingSensors));
      lastTelemetryTx = millis();
    }
    delay(20);
  }
  ax_offset = ax_sum / samples; ay_offset = ay_sum / samples;
  outgoingSensors.calibrationStatus = 100; tone(BUZZER_PIN, 1500, 300);
}

float getDistance() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2); digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10); digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 25000); 
  if (duration == 0) return 999;
  return (duration * 0.0343) / 2.0;
}

bool isClear() {
  float dist = getDistance(); outgoingSensors.distance = dist;
  if (dist < OBSTACLE_CM) { tone(BUZZER_PIN, 800, 80); allNeutral(); return false; }
  return true;
}

void liftLeg(int l) {
  for (int i = 0; i <= 10; i++) {
    setServo(leg[l][1], (FEMUR_NEUTRAL + bodyHeight) - (FEMUR_LIFT * i / 10));
    setServo(leg[l][2], TIBIA_NEUTRAL + (TIBIA_LIFT * i / 10)); delay(stepDelay);
  }
}

void lowerLeg(int l) {
  for (int i = 0; i <= 10; i++) {
    setServo(leg[l][1], (FEMUR_NEUTRAL + bodyHeight - FEMUR_LIFT) + (FEMUR_LIFT * i / 10));
    setServo(leg[l][2], (TIBIA_NEUTRAL + TIBIA_LIFT) - (TIBIA_LIFT * i / 10)); delay(stepDelay);
  }
}

void turnRight() {
  liftLeg(0); liftLeg(2);
  for (int i = 0; i <= 10; i++) {
    setServo(leg[0][0], HIP_NEUTRAL - (HIP_SWING * i / 10)); setServo(leg[2][0], HIP_NEUTRAL + (HIP_SWING * i / 10));
    delay(stepDelay);
  }
  lowerLeg(0); lowerLeg(2);
}

void walkForward() {
  if (!isClear()) return;
  liftLeg(0); liftLeg(3);
  for (int i = 0; i <= 10; i++) {
    setServo(leg[0][0], HIP_NEUTRAL + (HIP_SWING * i / 10)); setServo(leg[3][0], HIP_NEUTRAL + (HIP_SWING * i / 10));
    delay(stepDelay);
  }
  lowerLeg(0); lowerLeg(3);
}

void walkBackward() {
  liftLeg(0); liftLeg(3);
  for (int i = 0; i <= 10; i++) {
    setServo(leg[0][0], HIP_NEUTRAL - (HIP_SWING * i / 10)); setServo(leg[3][0], HIP_NEUTRAL - (HIP_SWING * i / 10));
    delay(stepDelay);
  }
  lowerLeg(0); lowerLeg(3);
}

void runAutoSequence(int sequenceId) {
  switch(sequenceId) {
    case 1: // Dance Routine
      bodyHeight = 10; allNeutral(); delay(150); bodyHeight = -10; allNeutral(); delay(150);
      break;
    case 2: // Hiii (Wave front-right leg)
      setServo(leg[1][0], HIP_NEUTRAL + 20); setServo(leg[1][1], FEMUR_NEUTRAL - 50); 
      for(int i=0; i<4; i++) {
        setServo(leg[1][2], TIBIA_NEUTRAL + 30); delay(100); setServo(leg[1][2], TIBIA_NEUTRAL - 20); delay(100);
      }
      allNeutral(); incomingData.activeMode = 0; 
      break;
    case 3: // Inplace Circular Turn
      turnRight();
      break;
      
    // ══════════════════════════════════════════════════
    //  INDIVIDUAL TARGETED IDLE EXPRESSIVE SUBMODES
    // ══════════════════════════════════════════════════
    case 4: { // Breathing Idle
      bodyHeight = sin(millis() / 400.0) * 6;
      allNeutral();
      break;
    }
    case 5: { // Look Around (Sway hips + sweep sonar distance profiling)
      float swing = sin(millis() / 500.0) * 20;
      for (int i = 0; i < 4; i++) setServo(leg[i][0], HIP_NEUTRAL + swing);
      break;
    }
    case 6: { // Stretch Routine (Cycling sequential cat stretch extensions)
      static int currentLeg = 0;
      static unsigned long lastStretch = 0;
      if (millis() - lastStretch > 2000) {
        liftLeg(currentLeg); delay(200); lowerLeg(currentLeg);
        currentLeg = (currentLeg + 1) % 4;
        lastStretch = millis();
      }
      break;
    }
    case 7: { // Shake / Shiver
      for(int i = 0; i < 3; i++) {
        setServo(leg[0][1], FEMUR_NEUTRAL + 6); setServo(leg[1][1], FEMUR_NEUTRAL - 6); delay(25);
        setServo(leg[0][1], FEMUR_NEUTRAL - 6); setServo(leg[1][1], FEMUR_NEUTRAL + 6); delay(25);
      }
      allNeutral();
      break;
    }
  }
}

void processJoysticks() {
  if (incomingData.activeMode == 99) { runAutoCalibration(); incomingData.activeMode = 0; return; }
  if (incomingData.activeMode > 0) { runAutoSequence(incomingData.activeMode); return; }

  stepDelay  = map(joy2X, 0, 1023, 25, 6);
  bodyHeight = map(joy2Y, 0, 1023, 10, -15);

  int deadzone  = 150;
  int fwdBack   = joy1Y - 512; int leftRight = joy1X - 512;

  if (abs(fwdBack) > abs(leftRight)) {
    if (fwdBack > deadzone) walkForward();
    else if (fwdBack < -deadzone) walkBackward();
    else applyIMUBalance(); 
  } else {
    if (leftRight > deadzone) turnRight();
    else if (leftRight < -deadzone) { // Left turn mapping placeholder shortcut
      liftLeg(0); liftLeg(2); lowerLeg(0); lowerLeg(2); 
    }
    else applyIMUBalance(); 
  }
}

void setup() {
  Serial.begin(115200); Wire.begin(21, 22);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT); pinMode(BUZZER_PIN, OUTPUT);
  tone(BUZZER_PIN, 1000, 200);

  setI2CChannel(SERVO_CH); pca.begin(); pca.setOscillatorFrequency(27000000); pca.setPWMFreq(SERVO_FREQ); delay(100);
  setI2CChannel(IMU_CH); mpu.begin();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous(true); esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) return;
  
  esp_now_peer_info_t remotePeer;
  memcpy(remotePeer.peer_addr, remoteMAC, 6);
  remotePeer.channel = 1; remotePeer.encrypt = false; remotePeer.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&remotePeer);

  esp_now_register_recv_cb(onDataRecv);
  outgoingSensors.calibrationStatus = 100;
  allNeutral();
}

void loop() {
  setI2CChannel(IMU_CH);
  sensors_event_t a, g, temp; mpu.getEvent(&a, &g, &temp);
  
  outgoingSensors.ax = a.acceleration.x; outgoingSensors.ay = a.acceleration.y; outgoingSensors.az = a.acceleration.z;
  outgoingSensors.gx = g.gyro.x; outgoingSensors.gy = g.gyro.y; outgoingSensors.gz = g.gyro.z;
  outgoingSensors.temp = temp.temperature;

  if (millis() - lastTelemetryTx > 60) { 
    isClear(); 
    esp_now_send(remoteMAC, (uint8_t *) &outgoingSensors, sizeof(outgoingSensors));
    lastTelemetryTx = millis();
  }
  processJoysticks();
  delay(10);
}