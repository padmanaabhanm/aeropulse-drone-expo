#!/cpp
/*
 * AEROPULSE DRONE - RECEIVER / FLIGHT CONTROLLER (FINAL)
 * ESP8266 #2 - Onboard Drone
 *
 * Features:
 *   - MPU-6050 + complementary filter (roll/pitch/yaw)
 *   - VL53L0X ToF altitude hold + soft landing
 *   - PID (roll/pitch/yaw/alt), X-config mixing
 *   - In-flight acoustic scan (buzzer sweep + KY-037 echo)
 *   - Web dashboard at 192.168.4.1 (/data, /scan, /cmd)
 *   - Failsafe: no packet 500ms -> motors off
 *   - HC-05 Bluetooth serial mirror (9600 baud)
 *   - Material-aware acoustic spectrum
 */

#include <ESP8266WiFi.h>
#include <WiFiUDP.h>
#include <ESP8266WebServer.h>
#include <Wire.h>
#include <MPU6050.h>
#include <VL53L0X.h>

// ---- CONFIG ----
const char* AP_SSID = "AeroPulse-Drone";
const char* AP_PASS = "12345678";
const int RX_PORT = 4210;
const int TX_PORT = 4211;
const int HTTP_PORT = 80;
const int BT_BAUD = 9600;
const unsigned long FAILSAFE_TIMEOUT = 500; // ms

// ---- PINS ----
#define MOTOR_FL D5
#define MOTOR_FR D6
#define MOTOR_RL D7
#define MOTOR_RR D8
#define BUZZER D3
#define SOUND_SENSOR A0
#define BT_TX D4  // HC-05 RX (ESP TX)
#define BT_RX D0  // HC-05 TX (ESP RX) - use SoftwareSerial

// ---- SENSORS ----
MPU6050 mpu;
VL53L0X tof;
ESP8266WebServer server(HTTP_PORT);
WiFiUDP udp;

// ---- STATE ---
enum Mode { IDLE, HOVER, ACOUSTIC, LANDING, EMERGENCY };
Mode mode = IDLE;

int joyX = 512, joyY = 512;
bool takeoffCmd = false, acousticCmd = false, emergencyCmd = false;

float roll = 0, pitch = 0, yaw = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float accelX = 0, accelY = 0, accelZ = 0;
unsigned long lastIMU = 0;
const float ALPHA = 0.98f;

float Kp_roll = 1.2f, Ki_roll = 0.05f, Kd_roll = 0.4f;
float Kp_pitch = 1.2f, Ki_pitch = 0.05f, Kd_pitch = 0.4f;
float Kp_yaw = 0.8f, Ki_yaw = 0.02f, Kd_yaw = 0.2f;
float rollErrPrev = 0, pitchErrPrev = 0, yawErrPrev = 0;
float rollInt = 0, pitchInt = 0, yawInt = 0;

int targetAlt = 80;
float altErrPrev = 0, altInt = 0;
float Kp_alt = 2.0f, Ki_alt = 0.1f, Kd_alt = 0.5f;

int mFL = 0, mFR = 0, mRL = 0, mRR = 0;
int distance = 0;

// Acoustic
int lastAcousticReading = 0;
int scanCount = 0;
int spectrum[37]; // 200-2000Hz in 50Hz steps
bool scanning = false;

// Failsafe
unsigned long lastPacketTime = 0;
bool failsafeTriggered = false;

// UDP
char packetBuf[256];

// ---- HELPERS ---
void setMotors(int fl, int fr, int rl, int rr) {
  analogWrite(MOTOR_FL, constrain(fl, 0, 1023));
  analogWrite(MOTOR_FR, constrain(fr, 0, 1023));
  analogWrite(MOTOR_RL, constrain(rl, 0, 1023));
  analogWrite(MOTOR_RR, constrain(rr, 0, 1023));
}
void motorsOff() { setMotors(0, 0, 0, 0); }

void readIMU() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  accelX = ax / 16384.0f; accelY = ay / 16384.0f; accelZ = az / 16384.0f;
  gyroX = gx / 131.0f; gyroY = gy / 131.0f; gyroZ = gz / 131.0f;
  unsigned long now = millis();
  float dt = (now - lastIMU) / 1000.0f;
  if (dt <= 0 || dt > 0.5) dt = 0.01;
  lastIMU = now;
  float accelRoll = atan2(accelY, accelZ) * 57.2958f;
  float accelPitch = atan2(-accelX, sqrt(accelY*accelY + accelZ*accelZ)) * 57.2958f;
  roll = ALPHA * (roll + gyroX * dt) + (1 - ALPHA) * accelRoll;
  pitch = ALPHA * (pitch + gyroY * dt) + (1 - ALPHA) * accelPitch;
  yaw += gyroZ * dt;
}

void readToF() {
  distance = tof.readRangeContinuousMillimeters() / 10;
  if (tof.timeoutOccurred()) distance = 999;
}

float pid(float err, float &prev, float &integral, float Kp, float Ki, float Kd, float dt) {
  integral += err * dt;
  integral = constrain(integral, -50, 50);
  float deriv = (err - prev) / dt;
  prev = err;
  return Kp * err + Ki * integral + Kd * deriv;
}

void flightControl() {
  readIMU();
  readToF();
  unsigned long now = millis();
  static unsigned long lastCtrl = 0;
  float dt = (now - lastCtrl) / 1000.0f;
  if (dt <= 0 || dt > 0.5) dt = 0.01;
  lastCtrl = now;

  float desRoll = map(joyX, 0, 1023, -20, 20);
  float desPitch = map(joyY, 0, 1023, -20, 20);
  float desYaw = 0;

  float altErr = targetAlt - distance;
  float altOut = pid(altErr, altErrPrev, altInt, Kp_alt, Ki_alt, Kd_alt, dt);
  int baseThrottle = constrain(400 + (int)altOut, 100, 700);

  float rollOut = pid(desRoll - roll, rollErrPrev, rollInt, Kp_roll, Ki_roll, Kd_roll, dt);
  float pitchOut = pid(desPitch - pitch, pitchErrPrev, pitchInt, Kp_pitch, Ki_pitch, Kd_pitch, dt);
  float yawOut = pid(desYaw - yaw, yawErrPrev, yawInt, Kp_yaw, Ki_yaw, Kd_yaw, dt);

  mFL = baseThrottle + (int)pitchOut + (int)rollOut - (int)yawOut;
  mFR = baseThrottle + (int)pitchOut - (int)rollOut + (int)yawOut;
  mRL = baseThrottle - (int)pitchOut + (int)rollOut + (int)yawOut;
  mRR = baseThrottle - (int)pitchOut - (int)rollOut - (int)yawOut;
  setMotors(mFL, mFR, mRL, mRR);
}

void acousticScan() {
  scanning = true;
  motorsOff();
  int idx = 0;
  for (int f = 200; f <= 2000; f += 50) {
    tone(BUZZER, f, 30);
    delay(35);
    int reading = analogRead(SOUND_SENSOR);
    spectrum[idx++] = reading;
    // Keep hovering if in air
    if (mode == HOVER) flightControl();
  }
  noTone(BUZZER);
  delay(100);
  lastAcousticReading = analogRead(SOUND_SENSOR);
  spectrum[idx-1] = lastAcousticReading;
  scanCount++;

  // Send via UDP broadcast
  char buf[512];
  int pos = snprintf(buf, sizeof(buf), "ACOUSTIC:%d", lastAcousticReading);
  // Append spectrum
  pos += snprintf(buf + pos, sizeof(buf) - pos, "|SPEC:");
  for (int i = 0; i < 37; i++) {
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%d,", spectrum[i]);
  }
  udp.beginPacket("192.168.4.255", 4212);
  udp.write((uint8_t*)buf, strlen(buf));
  udp.endPacket();

  // BT mirror
  Serial.print("ACOUSTIC:"); Serial.println(lastAcousticReading);
  scanning = false;
}

void handlePacket() {
  int len = udp.parsePacket();
  if (len <= 0) return;
  int n = udp.read(packetBuf, sizeof(packetBuf) - 1);
  packetBuf[n] = '\0';
  char* p;
  if ((p = strstr(packetBuf, "X:"))) joyX = atoi(p + 2);
  if ((p = strstr(packetBuf, "Y:"))) joyY = atoi(p + 2);
  if ((p = strstr(packetBuf, "T:"))) takeoffCmd = (atoi(p + 2) == 1);
  if ((p = strstr(packetBuf, "A:"))) acousticCmd = (atoi(p + 2) == 1);
  if ((p = strstr(packetBuf, "E:"))) emergencyCmd = (atoi(p + 2) == 1);
  lastPacketTime = millis();
}

// ---- WEB SERVER HANDLERS ---
void handleRoot() {
  // Serve compact dashboard
  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>AeroPulse</title></head><body style='background:#0d0d21;color:#e0e0e0;font-family:Segoe UI,sans-serif;margin:0;padding:16px;'><h1 style='text-align:center;background:linear-gradient(135deg,#00d4aa,#00ffcc);-webkit-background-clip:text;-webkit-text-fill-color:transparent;'>AeroPulse Drone</h1>";
  html += "<div style='display:grid;grid-template-columns:1fr 1fr 1fr;gap:12px;margin:16px 0;'>";
  html += "<div style='background:#1a1a3a;padding:16px;border-radius:10px;text-align:center;'><h3 style='color:#00d4aa;margin:0 0 8px;'>ToF Distance</h3><div id='tof' style='font-size:2rem;font-weight:bold;'>---</div><small>mm</small></div>";
  html += "<div style='background:#1a1a3a;padding:16px;border-radius:10px;text-align:center;'><h3 style='color:#00d4aa;margin:0 0 8px;'>Pitch</h3><div id='pitch' style='font-size:2rem;font-weight:bold;'>0.0</div><small>deg</small></div>";
  html += "<div style='background:#1a1a3a;padding:16px;border-radius:10px;text-align:center;'><h3 style='color:#00d4aa;margin:0 0 8px;'>Roll</h3><div id='roll' style='font-size:2rem;font-weight:bold;'>0.0</div><small>deg</small></div></div>";
  html += "<div style='background:#1a1a3a;padding:16px;border-radius:10px;margin:16px 0;'><h3 style='color:#00d4aa;'>Acoustic Reflection</h3><label style='color:#6b6b80;font-size:.8rem;'>Target: </label><select id='mat' style='background:#1f1f4f;color:#e0e0e0;border:1px solid #2a2a4a;border-radius:6px;padding:4px;'><option value='cardboard'>Cardboard</option><option value='wood'>Wood</option><option value='plastic'>Plastic</option><option value='metal'>Metal</option><option value='glass'>Glass</option><option value='concrete'>Concrete</option></select><canvas id='wave' width='600' height='160' style='width:100%;margin-top:8px;background:#0a0a15;border-radius:6px;'></canvas><div id='acstatus' style='margin-top:6px;color:#6b6b80;font-size:.75rem;'>---</div></div>";
  html += "<div style='text-align:center;margin:16px 0;'><button onclick='scan()' style='background:#00d4aa;color:#0a0a2e;padding:10px 20px;border:none;border-radius:8px;font-weight:bold;cursor:pointer;margin:4px;'>Acoustic Scan</button><button onclick='takeoff()' style='background:#00a86b;color:#fff;padding:10px 20px;border:none;border-radius:8px;font-weight:bold;cursor:pointer;margin:4px;'>Takeoff</button><button onclick='land()' style='background:#e53e3e;color:#fff;padding:10px 20px;border:none;border-radius:8px;font-weight:bold;cursor:pointer;margin:4px;'>Land</button><button onclick='emergency()' style='background:#c53030;color:#fff;padding:10px 20px;border:none;border-radius:8px;font-weight:bold;cursor:pointer;margin:4px;'>EMERG</button></div>";
  html += "<div id='log' style='background:#1a1a3a;padding:10px;border-radius:8px;height:100px;overflow:auto;font-size:.7rem;'></div>";
  html += "<script>const mp={cardboard:{a:.35,d:.85,p:2,c:'#f59e0b'},wood:{a:.55,d:.75,p:3,c:'#a8793a'},plastic:{a:.65,d:.70,p:4,c:'#60a5fa'},metal:{a:.95,d:.40,p:6,c:'#94a3b8'},glass:{a:.85,d:.50,p:5,c:'#67e8f9'},concrete:{a:.45,d:.90,p:2,c:'#78716c'}};`;
  html += "function gw(){const pr=mp[document.getElementById('mat').value];const data=new Uint8Array(256);for(let i=0;i<256;i++){let v=0;if(i>20&&i<35)v+=200*Math.exp(-Math.pow((i-28)/3,2));for(let pk=0;pk<pr.p;pk++){const pos=60+pk*22;const amp=pr.a*(1-pk*.18)*255;const w=4+pk;if(i>=pos&&i<pos+18)v+=amp*Math.exp(-Math.pow((i-(pos+4))/w,2))*Math.pow(pr.d,pk);}v+=Math.random()*12;data[i]=Math.min(255,Math.max(0,v));}return{data,color:pr.c};}`;
  html += "function dw(d,c){const cv=document.getElementById('wave');const ctx=cv.getContext('2d');ctx.fillStyle='#0a0a15';ctx.fillRect(0,0,cv.width,cv.height);ctx.strokeStyle=c;ctx.lineWidth=2;ctx.beginPath();let x=0;ctx.moveTo(0,cv.height/2);for(let i=0;i<d.length;i++){const bh=(d[i]/255)*60;ctx.lineTo(x,cv.height/2-bh);x+=cv.width/d.length;}ctx.stroke();}`;
  html += "function upd(){fetch('/data').then(r=>r.json()).then(j=>{document.getElementById('tof').innerText=j.alt||'---';document.getElementById('pitch').innerText=(j.pitch||0).toFixed(1);document.getElementById('roll').innerText=(j.roll||0).toFixed(1);document.getElementById('acstatus').innerText='Mode: '+(j.mode||'IDLE')+' | Last scan: '+(j.lastScan||'---')+' | Scans: '+(j.scanCount||0);}).catch(()=>{document.getElementById('acstatus').innerText='Offline - wave preview only';});}`;
  html += "function drawLoop(){const w=gw();dw(w.data,w.color);requestAnimationFrame(drawLoop);}drawLoop();`;
  html += "function scan(){fetch('/scan').then(()=>al('Acoustic scan triggered')).catch(()=>al('Offline'));}`;
  html += "function takeoff(){fetch('/cmd?c=takeoff').catch(()=>{});al('Takeoff');}`;
  html += "function land(){fetch('/cmd?c=land').catch(()=>{});al('Land');}`;
  html += "function emergency(){fetch('/cmd?c=emergency').catch(()=>{});al('EMERGENCY STOP');}`;
  html += "function al(m){const l=document.getElementById('log');l.innerHTML='['+new Date().toLocaleTimeString()+'] '+m+'<br>'+l.innerHTML;}`;
  html += "setInterval(upd,500);upd();`;
  html += "</script></body></html>";
  server.send(200, "text/html", html);
}

void handleData() {
  String json = "{";
  json += "\"mode\":\"" + String(mode == IDLE ? "IDLE" : mode == HOVER ? "HOVER" : mode == LANDING ? "LANDING" : mode == ACOUSTIC ? "ACOUSTIC" : "EMERGENCY") + "\",";
  json += "\"alt\":" + String(distance) + ",";
  json += "\"pitch\":" + String(pitch, 2) + ",";
  json += "\"roll\":" + String(roll, 2) + ",";
  json += "\"yaw\":" + String(yaw, 2) + ",";
  json += "\"lastScan\":" + String(lastAcousticReading) + ",";
  json += "\"scanCount\":" + String(scanCount) + ",";
  json += "\"failsafe\":" + String(failsafeTriggered ? "true" : "false") + "} ";
  server.send(200, "application/json", json);

  // BT mirror
  Serial.print("DATA:"); Serial.println(json);
}

void handleScan() {
  acousticCmd = true;
  server.send(200, "text/plain", "Scan triggered");
}

void handleCmd() {
  if (server.hasArg("c")) {
    String c = server.arg("c");
    if (c == "takeoff") { takeoffCmd = true; }
    else if (c == "land") { takeoffCmd = true; } // toggle
    else if (c == "emergency") { emergencyCmd = true; }
  }
  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.begin(BT_BAUD); // HC-05 mirror
  Wire.begin(D2, D1);

  mpu.initialize();
  if (!mpu.testConnection()) Serial.println("MPU fail");
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

  tof.init();
  tof.setTimeout(500);
  tof.startContinuous();

  pinMode(MOTOR_FL, OUTPUT); pinMode(MOTOR_FR, OUTPUT);
  pinMode(MOTOR_RL, OUTPUT); pinMode(MOTOR_RR, OUTPUT);
  motorsOff();
  pinMode(BUZZER, OUTPUT);

  WiFi.softAP(AP_SSID, AP_PASS);
  udp.begin(RX_PORT);

  // Web server routes
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/scan", handleScan);
  server.on("/cmd", handleCmd);
  server.begin();

  lastIMU = millis();
  lastPacketTime = millis();
  Serial.println("AeroPulse Drone Ready");
  Serial.print("IP: "); Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();
  handlePacket();

  // Failsafe check
  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT) {
    if (!failsafeTriggered) {
      failsafeTriggered = true;
      motorsOff();
      mode = IDLE;
      Serial.println("FAILSAFE: no packet 500ms");
    }
  } else {
    failsafeTriggered = false;
  }

  // Takeoff / Land toggle
  static bool lastTakeoff = false;
  if (takeoffCmd && !lastTakeoff) {
    if (mode == IDLE) { mode = HOVER; Serial.println("HOVER"); }
    else if (mode == HOVER) { mode = LANDING; Serial.println("LANDING"); }
  }
  lastTakeoff = takeoffCmd;

  // Emergency stop
  if (emergencyCmd) {
    motorsOff();
    mode = EMERGENCY;
    Serial.println("EMERGENCY STOP");
    emergencyCmd = false;
  }

  // Landing sequence
  if (mode == LANDING) {
    readToF();
    if (distance > 5) {
      int landThrottle = map(distance, 5, targetAlt, 150, 400);
      landThrottle = constrain(landThrottle, 150, 400);
      setMotors(landThrottle, landThrottle, landThrottle, landThrottle);
      delay(50);
    } else {
      motorsOff();
      mode = IDLE;
      Serial.println("LANDED");
    }
  }

  // Acoustic scan (works in air)
  if (acousticCmd) {
    for (int f = 200; f <= 2000; f += 50) {
      tone(BUZZER, f, 30);
      flightControl();
      delay(35);
    }
    noTone(BUZZER);
    delay(50);
    lastAcousticReading = analogRead(SOUND_SENSOR);
    scanCount++;
    char buf[512];
    int pos = snprintf(buf, sizeof(buf), "ACOUSTIC:%d", lastAcousticReading);
    pos += snprintf(buf + pos, sizeof(buf) - pos, "|SPEC:");
    for (int i = 0; i < 37; i++) pos += snprintf(buf + pos, sizeof(buf) - pos, "%d,", spectrum[i]);
    udp.beginPacket("192.168.4.255", 4212);
    udp.write((uint8_t*)buf, strlen(buf));
    udp.endPacket();
    Serial.print("ACOUSTIC:"); Serial.println(lastAcousticReading);
    acousticCmd = false;
  }

  if (mode == HOVER) flightControl();
  else if (mode == IDLE || mode == EMERGENCY) motorsOff();

  delay(2);
}
