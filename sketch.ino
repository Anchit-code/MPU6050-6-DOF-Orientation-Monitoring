/*
  MYSTIC AI - Predictive Maintenance Prototype (ESP32) - v3
  Wiring WITH transistor driver: GPIO25 -> 1k -> NPN base, emitter to GND,
  collector to motor (-), motor (+) to VIN, 1N4007 diode across motor (stripe to VIN).

  MPU6050 : SDA=GPIO21, SCL=GPIO22, VCC=3V3, GND=GND
  OLED    : SDA=GPIO21, SCK(SCL)=GPIO22, VDD=3V3, GND=GND
  Green LED: GPIO26 -> 220R -> LED long leg, short leg -> GND
  Red LED  : GPIO27 -> 220R -> LED long leg, short leg -> GND
  Buzzer   : (+) GPIO33, (-) GND
  Button   : GPIO4 to GND (INPUT_PULLUP)
  Motor    : driven by transistor on GPIO25 (always on after boot)

  Libraries: Adafruit SSD1306, Adafruit GFX
  Dashboard: Wi-Fi "MysticAI-Demo" (pass: mystic123) -> http://192.168.4.1
*/

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- Pins ----------
#define PIN_MOTOR  25
#define PIN_GREEN  26
#define PIN_RED    27
#define PIN_BUZZ   33
#define PIN_BTN    4

// ---------- Settings (tune these) ----------
const int   LEARN_SECONDS = 60;
const float SIGMA_LIMIT   = 3.0;
const int   CONSEC_NEEDED = 3;
const int   SAMPLES_PER_WINDOW = 200;   // 200 samples @ 5 ms = 1 s
const char* AP_SSID = "MysticAI-Demo";
const char* AP_PASS = "mystic123";

// ---------- Globals ----------
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
WebServer server(80);

uint8_t mpuAddr = 0x68;
bool mpuOk = false;
bool oledOk = false;

enum State { IDLE, LEARNING, MONITOR };
State state = IDLE;

unsigned long lastSample = 0;
int   n = 0;
double wSum = 0, wSumSq = 0;
float feat = 0;

int    learnCount = 0;
double learnSum = 0, learnSumSq = 0;
float  baseMean = 0, baseSd = 0.001;

int  strikes = 0;
bool anomaly = false;
float zScore = 0;

#define HIST_N 60
float hist[HIST_N];
int histCount = 0, histIdx = 0;

// ---------- I2C helpers ----------
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void scanI2C() {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.print("  found 0x"); Serial.println(a, HEX);
      found++;
    }
  }
  if (!found) Serial.println("  nothing found - check SDA/SCL/VCC/GND wires");
}

// ---------- MPU6050 ----------
bool mpuInit() {
  if (i2cPresent(0x68)) mpuAddr = 0x68;
  else if (i2cPresent(0x69)) mpuAddr = 0x69;
  else return false;

  Wire.beginTransmission(mpuAddr);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0);     // wake up
  Wire.endTransmission(true);
  delay(100);
  return true;
}

float readMagnitude() {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission(false);
  if (Wire.requestFrom(mpuAddr, (uint8_t)6, (uint8_t)true) != 6) return 0;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  float x = ax / 16384.0, y = ay / 16384.0, z = az / 16384.0;
  return sqrt(x * x + y * y + z * z);
}

// ---------- State control ----------
void startLearning() {
  state = LEARNING;
  learnCount = 0; learnSum = 0; learnSumSq = 0;
  strikes = 0; anomaly = false;
  histCount = 0; histIdx = 0;
}

void addHist(float v) {
  hist[histIdx] = v;
  histIdx = (histIdx + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

void processWindow(float f) {
  feat = f;
  addHist(f);

  if (state == LEARNING) {
    learnSum += f;
    learnSumSq += f * f;
    learnCount++;
    if (learnCount >= LEARN_SECONDS) {
      baseMean = learnSum / learnCount;
      float var = learnSumSq / learnCount - baseMean * baseMean;
      baseSd = sqrt(var > 0 ? var : 0);
      if (baseSd < 0.15 * baseMean) baseSd = 0.15 * baseMean;
      if (baseSd < 0.001) baseSd = 0.001;
      state = MONITOR;
      strikes = 0;
    }
  } else if (state == MONITOR) {
    zScore = (f - baseMean) / baseSd;
    if (fabs(zScore) > SIGMA_LIMIT) strikes++; else strikes = 0;
    anomaly = (strikes >= CONSEC_NEEDED);
  }
}

// ---------- Outputs ----------
void updateOutputs() {
  bool healthy = (state == MONITOR && !anomaly);
  digitalWrite(PIN_GREEN, healthy ? HIGH : LOW);
  digitalWrite(PIN_RED,   anomaly ? HIGH : LOW);
  digitalWrite(PIN_BUZZ,  anomaly ? HIGH : LOW);
  if (state == LEARNING) digitalWrite(PIN_GREEN, (millis() / 300) % 2);

  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.println("MYSTIC AI");
  oled.setTextSize(2);
  oled.setCursor(0, 16);
  if (!mpuOk)                 oled.println("No sensor");
  else if (state == IDLE)     oled.println("Press btn");
  else if (state == LEARNING) oled.println("Learning");
  else if (anomaly)           oled.println("ANOMALY!");
  else                        oled.println("Healthy");
  oled.setTextSize(1);
  oled.setCursor(0, 44);
  oled.print("Vib: "); oled.print(feat * 1000, 1); oled.println(" mg");
  oled.setCursor(0, 55);
  if (state == LEARNING) {
    oled.print("Learned "); oled.print(learnCount); oled.print("/"); oled.print(LEARN_SECONDS); oled.print("s");
  } else if (state == MONITOR) {
    oled.print("Limit: "); oled.print((baseMean + SIGMA_LIMIT * baseSd) * 1000, 1); oled.print(" mg");
  }
  oled.display();
}

// ---------- Web dashboard ----------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mystic AI Dashboard</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#f4f6f8;color:#111}
header{background:#12304a;color:#fff;padding:14px 16px;font-size:20px;font-weight:600}
header small{display:block;font-weight:400;font-size:13px;opacity:.8}
.card{background:#fff;margin:12px;padding:16px;border-radius:12px;box-shadow:0 1px 3px #0002}
#status{font-size:30px;font-weight:700;text-align:center;padding:22px;border-radius:12px;color:#fff;background:#888}
.row{display:flex;gap:10px}.row div{flex:1;text-align:center}
.row b{display:block;font-size:22px}.row span{font-size:12px;color:#555}
canvas{width:100%;height:160px;display:block}
.hint{font-size:12px;color:#555;text-align:center}
</style></head><body>
<header>Mystic AI<small>Machine health view &middot; Fan #1</small></header>
<div class="card"><div id="status">Connecting...</div></div>
<div class="card"><div class="row">
<div><b id="v">-</b><span>Vibration (mg)</span></div>
<div><b id="m">-</b><span>Normal (mg)</span></div>
<div><b id="t">-</b><span>Alert limit (mg)</span></div></div></div>
<div class="card"><canvas id="c" width="600" height="320"></canvas>
<div class="hint">Blue = live vibration &middot; Red dashed = alert limit</div></div>
<script>
function draw(h,t){var c=document.getElementById('c'),x=c.getContext('2d');
x.clearRect(0,0,c.width,c.height);if(!h.length)return;
var mx=Math.max.apply(null,h.concat([t||0]))*1.2||1;
function y(v){return c.height-v/mx*c.height}
x.beginPath();h.forEach(function(v,i){var px=i/59*c.width;i?x.lineTo(px,y(v)):x.moveTo(px,y(v))});
x.strokeStyle='#2563eb';x.lineWidth=3;x.stroke();
if(t){x.setLineDash([10,8]);x.strokeStyle='#dc2626';x.beginPath();x.moveTo(0,y(t));x.lineTo(c.width,y(t));x.stroke();x.setLineDash([])}}
function tick(){fetch('/data').then(function(r){return r.json()}).then(function(d){
var s=document.getElementById('status');
if(!d.sensor){s.textContent='Sensor not found';s.style.background='#7c3aed'}
else if(d.state==0){s.textContent='Press button on device';s.style.background='#888'}
else if(d.state==1){s.textContent='Learning normal... '+d.learned+'/'+d.total+'s';s.style.background='#d97706'}
else if(d.anomaly){s.textContent='ANOMALY DETECTED';s.style.background='#dc2626'}
else{s.textContent='HEALTHY';s.style.background='#16a34a'}
document.getElementById('v').textContent=d.feat.toFixed(1);
document.getElementById('m').textContent=d.state==2?d.mean.toFixed(1):'-';
document.getElementById('t').textContent=d.state==2?d.limit.toFixed(1):'-';
draw(d.hist,d.state==2?d.limit:0)}).catch(function(){})}
setInterval(tick,1000);tick();
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleData() {
  String j = "{";
  j += "\"state\":" + String((int)state);
  j += ",\"sensor\":" + String(mpuOk ? "true" : "false");
  j += ",\"anomaly\":" + String(anomaly ? "true" : "false");
  j += ",\"feat\":" + String(feat * 1000, 2);
  j += ",\"mean\":" + String(baseMean * 1000, 2);
  j += ",\"limit\":" + String((baseMean + SIGMA_LIMIT * baseSd) * 1000, 2);
  j += ",\"learned\":" + String(learnCount);
  j += ",\"total\":" + String(LEARN_SECONDS);
  j += ",\"hist\":[";
  int start = (histCount < HIST_N) ? 0 : histIdx;
  for (int i = 0; i < histCount; i++) {
    if (i) j += ",";
    j += String(hist[(start + i) % HIST_N] * 1000, 2);
  }
  j += "]}";
  server.send(200, "application/json", j);
}

// ---------- Setup / Loop ----------
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_MOTOR, OUTPUT);
  digitalWrite(PIN_MOTOR, HIGH);   // fan runs normally
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_BUZZ, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);

  Wire.begin(21, 22);
  Wire.setClock(100000);   // slower, more reliable on breadboard wires
  scanI2C();

  mpuOk = mpuInit();
  Serial.println(mpuOk ? "MPU6050: OK" : "MPU6050: NOT FOUND (check wiring)");

  if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) oledOk = true;
  else if (oled.begin(SSD1306_SWITCHCAPVCC, 0x3D)) oledOk = true;
  Serial.println(oledOk ? "OLED: OK" : "OLED: NOT FOUND (check wiring)");

  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
  Serial.print("Dashboard: http://");
  Serial.println(WiFi.softAPIP());

  lastSample = micros();
  updateOutputs();
}

void loop() {
  server.handleClient();

  static bool lastBtn = HIGH;
  static unsigned long lastPress = 0;
  bool b = digitalRead(PIN_BTN);
  if (lastBtn == HIGH && b == LOW && millis() - lastPress > 300) {
    lastPress = millis();
    startLearning();
  }
  lastBtn = b;

  if (micros() - lastSample >= 5000) {
    lastSample = micros();
    float m = readMagnitude();
    wSum += m;
    wSumSq += (double)m * m;
    n++;
    if (n >= SAMPLES_PER_WINDOW) {
      double mean = wSum / n;
      double var = wSumSq / n - mean * mean;
      float f = sqrt(var > 0 ? var : 0);
      n = 0; wSum = 0; wSumSq = 0;
      processWindow(f);
      updateOutputs();
      Serial.printf("state=%d vib=%.2f mg z=%.2f anomaly=%d\n", state, f * 1000, zScore, anomaly);
    }
  }
}
