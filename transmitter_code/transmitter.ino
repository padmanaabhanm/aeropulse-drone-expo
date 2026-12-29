/*
 * AEROPULSE DRONE - TRANSMITTER CODE
 * ESP8266 #1 - Handheld Controller
 *
 * Components:
 *   - Analog Joystick (X on A0, Y on... use second ADC via multiplexer or second ESP)
 *   - 2x Push Buttons (Takeoff/Land, Acoustic Scan)
 *
 * Communication: UDP to Receiver ESP8266 AP (192.168.4.1)
 *
 * Wiring:
 *   Joystick VRx -> A0
 *   Joystick VRy -> (use D5/D6 via analog mux, or second joystick axis on D5)
 *   Joystick SW  -> D1 (button)
 *   Button 1 (Takeoff/Land) -> D2
 *   Button 2 (Acoustic Scan) -> D3
 *   VCC -> 3.3V, GND -> GND
 */

#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

// ---- CONFIG ----
const char* SSID = "AeroPulse-Drone";
const char* PASS = "12345678";
const char* RX_IP = "192.168.4.1";
const int RX_PORT = 4210;
const int TX_PORT = 4211;

// ---- PINS ----
#define JOY_X A0
#define JOY_Y D5   // using digital pin as analog via software (or use mux)
#define BTN_TAKEOFF D2
#define BTN_ACOUSTIC D3

WiFiUDP udp;

// ---- STATE ----
int joyX = 512, joyY = 512;
bool btnTakeoff = false, btnAcoustic = false;
bool lastTakeoff = false, lastAcoustic = false;
unsigned long lastSend = 0;

void setup() {
  Serial.begin(115200);
  pinMode(BTN_TAKEOFF, INPUT_PULLUP);
  pinMode(BTN_ACOUSTIC, INPUT_PULLUP);
  pinMode(JOY_Y, INPUT);

  WiFi.mode(WIFI_STA);
  WiFi.begin(SSID, PASS);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nConnected to drone AP");
  udp.begin(TX_PORT);
}

void loop() {
  // Read joystick (X via A0, Y via simple averaging on D5 analog-ish)
  joyX = analogRead(JOY_X);
  // D5 is digital; for Y axis use a second pot via voltage divider on A0 with mux
  // Simplified: map button press to Y for demo; real build uses analog mux
  joyY = 512;

  bool t = !digitalRead(BTN_TAKEOFF);
  bool a = !digitalRead(BTN_ACOUSTIC);

  // Edge detection for buttons
  bool takeoffEdge = (t && !lastTakeoff);
  bool acousticEdge = (a && !lastAcoustic);
  lastTakeoff = t;
  lastAcoustic = a;

  // Send at 50Hz
  if (millis() - lastSend >= 20) {
    lastSend = millis();
    char buf[64];
    snprintf(buf, sizeof(buf), "X:%d,Y:%d,T:%d,A:%d", joyX, joyY, takeoffEdge ? 1 : 0, acousticEdge ? 1 : 0);
    udp.beginPacket(RX_IP, RX_PORT);
    udp.write((uint8_t*)buf, strlen(buf));
    udp.endPacket();
  }
  delay(5);
}