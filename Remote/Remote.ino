#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <esp_now.h>
#include "esp_wifi.h"

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define VRX1 34
#define VRY1 35
#define VRX2 32
#define VRY2 33
#define SW1 25  // SELECT
#define SW2 26  // BACK

uint8_t receiverMAC[] = {0xB0, 0xCB, 0xD8, 0xCD, 0xD2, 0xA8};

struct __attribute__((packed)) JoystickData {
  int x1; int y1; int x2; int y2;
  int activeMode; 
};
JoystickData outgoingData;

struct __attribute__((packed)) SensorData {
  float ax, ay, az;
  float gx, gy, gz;
  float temp;
  float distance;
  int calibrationStatus;
};
SensorData incomingSensors;

esp_now_peer_info_t peerInfo;

void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {}
void onDataRecv(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingBytes, int len) {
  if (len == sizeof(incomingSensors)) memcpy(&incomingSensors, incomingBytes, sizeof(incomingSensors));
}

// Menu Navigation States
const char* menuItems[] = {"1. Manual Control", "2. Auto Mode", "3. Auto Calibration", "4. ABOUT"};
const int menuSize = 4;
int menuIndex = 0;

const char* autoItems[] = {"Dance Routine", "Hiii (Leg Wave)", "Inplace Circular", "Idle/Expressive >"};
int autoSelection = 0;
const int autoSize = 4;

const char* idleItems[] = {"Breathing Idle", "Look Around", "Stretch Routine", "Shake / Shiver"};
int idleSelection = 0;
const int idleSize = 4;

int currentScreen = 0; // 0=Main Menu, 1=Manual, 2=Auto Menu, 3=Idle Menu, 4=Calibration, 5=About

unsigned long lastMove = 0;
const int moveDelay = 220;
unsigned long lastTxTime = 0;
const int txInterval = 50; 

void startupAnimation() {
  display.clearDisplay();
  for (int i = 0; i <= 128; i += 8) {
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, WHITE);
    display.fillRect(10, 28, i * 108 / 128, 8, WHITE);
    display.setCursor(18, 10); display.setTextSize(1); display.setTextColor(WHITE);
    display.println("AERIS SPIDERBOT"); display.display(); delay(15);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(SW1, INPUT_PULLUP); pinMode(SW2, INPUT_PULLUP);
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) while (1);
  display.stopscroll();
  startupAnimation();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous(true); esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); esp_wifi_set_promiscuous(false);
  if (esp_now_init() != ESP_OK) return;

  memcpy(peerInfo.peer_addr, receiverMAC, 6);
  peerInfo.channel = 1; peerInfo.encrypt = false; peerInfo.ifidx = WIFI_IF_STA; 
  if (esp_now_add_peer(&peerInfo) != ESP_OK) return;
  
  esp_now_register_send_cb(onDataSent); esp_now_register_recv_cb(onDataRecv);
  outgoingData.activeMode = 0; 
}

void drawMenu() {
  display.clearDisplay(); display.setCursor(36, 0); display.println("MAIN MENU");
  display.drawLine(0, 9, 128, 9, WHITE);
  for (int i = 0; i < menuSize; i++) {
    if (i == menuIndex) { display.fillRoundRect(0, 13 + (i * 12), 128, 11, 2, WHITE); display.setTextColor(BLACK); }
    else display.setTextColor(WHITE);
    display.setCursor(5, 15 + (i * 12)); display.println(menuItems[i]);
  }
  display.display();
}

void manualControlScreen() {
  display.clearDisplay(); display.setCursor(0, 0);
  display.print("J1:"); display.print(outgoingData.x1); display.print(","); display.print(outgoingData.y1);
  display.print(" J2:Y"); display.println(outgoingData.y2);
  display.drawLine(0, 10, 128, 10, WHITE);
  display.setCursor(0, 14);
  display.print("SONAR: "); display.print(incomingSensors.distance, 1); display.println(" cm");
  display.print("Acc: "); display.print(incomingSensors.ax, 1); display.print(","); display.print(incomingSensors.ay, 1); display.println("");
  display.print("Gyr: "); display.print(incomingSensors.gx, 1); display.print(","); display.print(incomingSensors.gy, 1); display.println("");
  display.print("Temp: "); display.print(incomingSensors.temp, 1); display.println(" C");
  display.setCursor(0, 56); display.println("BACK = Exit Mode"); display.display();
}

void autoModeScreen() {
  display.clearDisplay(); display.setCursor(16, 0); display.println("SELECT AUTO MODE");
  display.drawLine(0, 10, 128, 10, WHITE);
  for (int i = 0; i < autoSize; i++) {
    if (autoSelection == i) { display.fillRoundRect(0, 13 + (i * 10), 128, 9, 1, WHITE); display.setTextColor(BLACK); }
    else display.setTextColor(WHITE);
    display.setCursor(5, 14 + (i * 10)); display.println(autoItems[i]);
  }
  display.display();
}

void idleModeScreen() {
  display.clearDisplay(); display.setCursor(16, 0); display.println("EXPRESSIVE MODES");
  display.drawLine(0, 10, 128, 10, WHITE);
  for (int i = 0; i < idleSize; i++) {
    if (idleSelection == i) { display.fillRoundRect(0, 13 + (i * 10), 128, 9, 1, WHITE); display.setTextColor(BLACK); }
    else display.setTextColor(WHITE);
    display.setCursor(5, 14 + (i * 10)); display.println(idleItems[i]);
  }
  display.display();
}

void calibrationScreen() {
  display.clearDisplay(); display.setCursor(16, 0); display.println("AUTO CALIBRATION");
  display.drawLine(0, 10, 128, 10, WHITE); display.setCursor(10, 24);
  if (incomingSensors.calibrationStatus < 100) {
    display.println("Calibrating IMU..."); display.setCursor(10, 36);
    display.print("Progress: "); display.print(incomingSensors.calibrationStatus); display.println("%");
  } else {
    display.println("✅ Calibration Done!"); display.setCursor(10, 36); display.println("Status: Ready");
  }
  display.setCursor(0, 56); display.println("BACK = Return Menu"); display.display();
}

void aboutScreen() {
  display.clearDisplay(); display.setCursor(0, 0); display.println("ABOUT AERIS");
  display.drawLine(0, 10, 128, 10, WHITE); display.setCursor(0, 15);
  display.println("Quadruped SpiderBot\ngithub.com/AlienMinus/\nAERIS-SpiderBot"); display.display();
}

void loop() {
  int rawX1 = analogRead(VRX1); int rawY1 = analogRead(VRY1);
  int rawX2 = analogRead(VRX2); int rawY2 = analogRead(VRY2);

  if (millis() - lastTxTime >= txInterval) {
    if (currentScreen == 1) { // Manual Mode Execution
      outgoingData.x1 = rawX1; outgoingData.y1 = rawY1;
      outgoingData.x2 = rawX2; outgoingData.y2 = rawY2;
      outgoingData.activeMode = 0;
    } else if (currentScreen == 2) { // General Auto Option Mode
      outgoingData.activeMode = (autoSelection == 3) ? 0 : (autoSelection + 1); 
    } else if (currentScreen == 3) { // Idle Submenu Modes
      outgoingData.activeMode = idleSelection + 4; // 4=Breathing, 5=Look, 6=Stretch, 7=Shiver
    } else if (currentScreen == 4) { // Calibration Code Execution Link
      outgoingData.activeMode = 99;
    } else {
      outgoingData.x1 = 2048; outgoingData.y1 = 2048; outgoingData.x2 = 2048; outgoingData.y2 = 2048;
      outgoingData.activeMode = 0;
    }
    esp_now_send(receiverMAC, (uint8_t *) &outgoingData, sizeof(outgoingData));
    lastTxTime = millis();
  }

  int navY = rawY1;
  if (millis() - lastMove > moveDelay) {
    if (currentScreen == 0) { // Main Menu Scrolling
      if (navY < 1000) { menuIndex--; if (menuIndex < 0) menuIndex = menuSize - 1; lastMove = millis(); }
      if (navY > 3000) { menuIndex++; if (menuIndex >= menuSize) menuIndex = 0; lastMove = millis(); }
    } else if (currentScreen == 2) { // Auto Submenu Scrolling
      if (navY < 1000) { autoSelection--; if (autoSelection < 0) autoSelection = autoSize - 1; lastMove = millis(); }
      if (navY > 3000) { autoSelection++; if (autoSelection >= autoSize) autoSelection = 0; lastMove = millis(); }
    } else if (currentScreen == 3) { // Idle Submenu Scrolling
      if (navY < 1000) { idleSelection--; if (idleSelection < 0) idleSelection = idleSize - 1; lastMove = millis(); }
      if (navY > 3000) { idleSelection++; if (idleSelection >= idleSize) idleSelection = 0; lastMove = millis(); }
    }
  }

  if (digitalRead(SW1) == LOW) { // SELECT
    if (currentScreen == 0) {
      if (menuIndex == 0) currentScreen = 1;
      else if (menuIndex == 1) currentScreen = 2;
      else if (menuIndex == 2) currentScreen = 4;
      else if (menuIndex == 3) currentScreen = 5;
    } else if (currentScreen == 2 && autoSelection == 3) {
      currentScreen = 3; // Dive into Expressive Idle Options
    }
    delay(200);
  }

  if (digitalRead(SW2) == LOW) { // BACK
    if (currentScreen == 3) currentScreen = 2; // Return from Idle submenu to Auto menu
    else currentScreen = 0; // Return to Main Menu
    outgoingData.activeMode = 0; delay(200);
  }

  switch (currentScreen) {
    case 0: drawMenu();            break;
    case 1: manualControlScreen(); break;
    case 2: autoModeScreen();      break;
    case 3: idleModeScreen();      break;
    case 4: calibrationScreen();   break;
    case 5: aboutScreen();         break;
  }
  delay(10);
}