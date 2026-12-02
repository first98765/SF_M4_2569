
#define PZEM_BOARD_ESP32_CLASSIC

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <PZEM004T.h>
#include <math.h>

// =====================================================
// 1. HARDWARE CONFIGURATION
// =====================================================

#define PZEM_RX_PIN 18
#define PZEM_TX_PIN 19

#define RELAY_PIN 13

// เปลี่ยนเป็น LOW หาก Relay ของคุณเป็น Active LOW
#define RELAY_ON_LEVEL LOW
#define RELAY_OFF_LEVEL HIGH

const char* AP_SSID = "ESP32_ENERGY_CONTROL";
const char* AP_PASSWORD = "12345678";

// =====================================================
// 2. OBJECTS
// =====================================================

PZEM004T pzem(SoftSerial, PZEM_RX_PIN, PZEM_TX_PIN);

WebServer server(80);

// =====================================================
// 3. SYSTEM VARIABLES
// =====================================================

enum ControlMode {
  MODE_NONE,
  MODE_ENERGY,
  MODE_TIME,
  MODE_BOTH
};

enum StopReason {
  STOP_NONE,
  STOP_ENERGY,
  STOP_TIME,
  STOP_MANUAL,
  STOP_SENSOR_ERROR
};

struct Measurement {
  float voltage = NAN;
  float current = NAN;
  float power = NAN;
  float energy = NAN; // kWh
  float frequency = NAN;
  float pf = NAN;
  bool valid = false;
};

Measurement meter;

ControlMode controlMode = MODE_NONE;
StopReason stopReason = STOP_NONE;

bool relayRunning = false;
bool sessionStarted = false;

// Session limits
float energyLimitWh = 0;
uint32_t timeLimitMs = 0;

// PZEM baseline
float startEnergyKWh = 0;

// Session result
float usedEnergyWh = 0;

uint32_t sessionStartMs = 0;
uint32_t sessionElapsedMs = 0;

uint32_t lastMeterRead = 0;
uint32_t lastSuccessfulRead = 0;

uint8_t sensorErrorCount = 0;

const uint32_t METER_INTERVAL = 500;

// =====================================================
// 4. RELAY CONTROL
// =====================================================

void setRelay(bool state) {
  digitalWrite(
    RELAY_PIN,
    state ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL
  );

  relayRunning = state;
}

// =====================================================
// 5. SESSION CONTROL
// =====================================================

void stopSession(StopReason reason) {

  if (!relayRunning) return;

  setRelay(false);

  sessionElapsedMs = millis() - sessionStartMs;

  stopReason = reason;

  Serial.println();
  Serial.println("===== SESSION STOPPED =====");

  Serial.print("Energy: ");
  Serial.print(usedEnergyWh, 3);
  Serial.println(" Wh");

  Serial.print("Duration: ");
  Serial.print(sessionElapsedMs / 1000);
  Serial.println(" seconds");

  Serial.print("Reason: ");
  Serial.println((int)reason);
}

bool startSession(
  ControlMode mode,
  float energyWh,
  uint32_t minutes
) {

  // ต้องมีข้อมูล PZEM ที่อ่านได้ก่อนเริ่ม
  if (!meter.valid || isnan(meter.energy)) {
    return false;
  }

  if (relayRunning) {
    return false;
  }

  if (mode == MODE_NONE) return false;

  if (
    (mode == MODE_ENERGY || mode == MODE_BOTH) &&
    (!isfinite(energyWh) || energyWh <= 0)
  ) {
    return false;
  }

  if (
    (mode == MODE_TIME || mode == MODE_BOTH) &&
    minutes == 0
  ) {
    return false;
  }

  controlMode = mode;

  energyLimitWh = energyWh;

  timeLimitMs = minutes * 60000UL;

  // ตั้ง Baseline ก่อนเปิด Relay
  startEnergyKWh = meter.energy;

  usedEnergyWh = 0;

  sessionStartMs = millis();

  sessionElapsedMs = 0;

  stopReason = STOP_NONE;

  sessionStarted = true;

  sensorErrorCount = 0;

  setRelay(true);

  Serial.println("SESSION STARTED");

  return true;
}

// =====================================================
// 6. READ PZEM
// =====================================================

void readPZEM() {

  uint32_t now = millis();

  if (now - lastMeterRead < METER_INTERVAL) {
    return;
  }

  lastMeterRead = now;

  if (pzem.update()) {

    const PZEM004T::Measurements data =
      pzem.getData();

    // ตรวจสอบค่าที่อ่านได้
    if (
      isfinite(data.voltage) &&
      isfinite(data.current) &&
      isfinite(data.power) &&
      isfinite(data.energy) &&
      data.energy >= 0
    ) {

      meter.voltage = data.voltage;
      meter.current = data.current;
      meter.power = data.power;
      meter.energy = data.energy;
      meter.frequency = data.frequency;
      meter.pf = data.pf;

      meter.valid = true;

      sensorErrorCount = 0;

      lastSuccessfulRead = now;

      // คำนวณพลังงานเฉพาะ Session
      if (relayRunning) {

        float deltaKWh =
          meter.energy - startEnergyKWh;

        if (deltaKWh < -0.000001f) {

          // Energy meter ถูก Reset หรือค่าลดลงผิดปกติ
          stopSession(STOP_SENSOR_ERROR);

          return;
        }

        usedEnergyWh = deltaKWh * 1000.0f;

      }

    } else {

      sensorErrorCount++;

    }

  } else {

    sensorErrorCount++;

  }

  // Fail-safe: sensor อ่านข้อมูลไม่ได้ต่อเนื่อง
  if (relayRunning && sensorErrorCount >= 5) {

    stopSession(STOP_SENSOR_ERROR);

  }
}

// =====================================================
// 7. ENERGY & TIME CONTROLLER
// =====================================================

void checkControlLimits() {

  if (!relayRunning) return;

  uint32_t elapsed = millis() - sessionStartMs;

  sessionElapsedMs = elapsed;

  bool energyReached = false;
  bool timeReached = false;

  if (
    controlMode == MODE_ENERGY ||
    controlMode == MODE_BOTH
  ) {

    energyReached =
      usedEnergyWh >= energyLimitWh;

  }

  if (
    controlMode == MODE_TIME ||
    controlMode == MODE_BOTH
  ) {

    timeReached =
      elapsed >= timeLimitMs;

  }

  // Combined: เงื่อนไขใดถึงก่อนให้หยุด
  if (energyReached) {

    stopSession(STOP_ENERGY);

  }
  else if (timeReached) {

    stopSession(STOP_TIME);

  }
}

// =====================================================
// 8. STOP REASON TEXT
// =====================================================

String getStopReasonText() {

  switch (stopReason) {

    case STOP_ENERGY:
      return "Energy Limit Reached";

    case STOP_TIME:
      return "Time Limit Reached";

    case STOP_MANUAL:
      return "Manual Stop";

    case STOP_SENSOR_ERROR:
      return "PZEM Sensor Error";

    default:
      return "Not Started";

  }
}

// =====================================================
// 9. JSON STATUS API
// =====================================================

void handleStatus() {

  uint32_t elapsed = relayRunning
    ? millis() - sessionStartMs
    : sessionElapsedMs;

  float remainingWh = 0;

  if (
    controlMode == MODE_ENERGY ||
    controlMode == MODE_BOTH
  ) {

    remainingWh =
      max(0.0f, energyLimitWh - usedEnergyWh);

  }

  String json = "{";

  json += "\"valid\":" +
    String(meter.valid ? "true" : "false");

  json += ",\"running\":" +
    String(relayRunning ? "true" : "false");

  json += ",\"voltage\":" +
    String(meter.valid ? meter.voltage : 0, 1);

  json += ",\"current\":" +
    String(meter.valid ? meter.current : 0, 3);

  json += ",\"power\":" +
    String(meter.valid ? meter.power : 0, 1);

  json += ",\"energy\":" +
    String(meter.valid ? meter.energy : 0, 3);

  json += ",\"usedWh\":" +
    String(usedEnergyWh, 3);

  json += ",\"remainingWh\":" +
    String(remainingWh, 3);

  json += ",\"elapsedMs\":" +
    String(elapsed);

  json += ",\"energyLimit\":" +
    String(energyLimitWh, 2);

  json += ",\"timeLimitMs\":" +
    String(timeLimitMs);

  json += ",\"mode\":" +
    String((int)controlMode);

  json += ",\"reason\":\"" +
    getStopReasonText() + "\"";

  json += "}";

  server.send(
    200,
    "application/json",
    json
  );
}

// =====================================================
// 10. START API
// =====================================================

void handleStart() {

  if (!server.hasArg("mode")) {
    server.send(400, "text/plain", "Missing mode");
    return;
  }

  int mode = server.arg("mode").toInt();

  float energy = server.arg("energy").toFloat();

  uint32_t minutes =
    (uint32_t)server.arg("minutes").toInt();

  if (mode < MODE_ENERGY || mode > MODE_BOTH) {

    server.send(400, "text/plain", "Invalid mode");
    return;

  }

  bool result = startSession(
    (ControlMode)mode,
    energy,
    minutes
  );

  if (!result) {

    server.send(
      400,
      "text/plain",
      "Cannot start. Check PZEM or settings."
    );

    return;

  }

  server.send(200, "text/plain", "STARTED");
}

// =====================================================
// 11. STOP API
// =====================================================

void handleStop() {

  if (relayRunning) {

    stopSession(STOP_MANUAL);

  }

  server.send(200, "text/plain", "STOPPED");
}

// =====================================================
// 12. WEB DASHBOARD
// =====================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport"
 content="width=device-width, initial-scale=1.0">

<title>Energy Control</title>

<style>

:root {
  --bg:#0b1120;
  --card:#151f32;
  --border:#26354c;
  --blue:#3b82f6;
  --green:#22c55e;
  --red:#ef4444;
  --text:#f8fafc;
  --muted:#94a3b8;
}

* {
  box-sizing:border-box;
}

body {
  margin:0;
  padding:20px;
  background:var(--bg);
  color:var(--text);
  font-family:Arial,sans-serif;
}

.container {
  max-width:900px;
  margin:auto;
}

.header {
  display:flex;
  justify-content:space-between;
  align-items:center;
  margin-bottom:24px;
}

.brand {
  font-size:22px;
  font-weight:bold;
}

.subtitle {
  color:var(--muted);
  font-size:12px;
  margin-top:5px;
}

.status {
  padding:8px 13px;
  border-radius:20px;
  background:#16452c;
  color:#4ade80;
  font-size:12px;
}

.grid {
  display:grid;
  grid-template-columns:repeat(2,1fr);
  gap:15px;
}

.card {
  background:var(--card);
  border:1px solid var(--border);
  border-radius:16px;
  padding:20px;
  margin-bottom:15px;
}

.label {
  color:var(--muted);
  font-size:12px;
  text-transform:uppercase;
  letter-spacing:1px;
}

.big {
  font-size:38px;
  font-weight:bold;
  margin-top:12px;
}

.unit {
  font-size:17px;
  color:var(--blue);
}

.value {
  font-size:24px;
  font-weight:bold;
  margin-top:10px;
}

input,select {
  width:100%;
  padding:13px;
  margin-top:9px;
  background:#0b1120;
  color:white;
  border:1px solid var(--border);
  border-radius:9px;
  font-size:15px;
}

.field {
  margin-bottom:18px;
}

button {
  padding:15px;
  border:0;
  border-radius:10px;
  color:white;
  font-weight:bold;
  cursor:pointer;
  font-size:14px;
}

.actions {
  display:flex;
  gap:12px;
}

.actions button {
  flex:1;
}

.start {
  background:var(--green);
}

.stop {
  background:var(--red);
}

.bar {
  width:100%;
  height:10px;
  background:#334155;
  border-radius:20px;
  overflow:hidden;
  margin-top:12px;
}

.fill {
  height:100%;
  width:0%;
  background:var(--blue);
  transition:width .4s;
}

.summary {
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:15px;
}

.small {
  font-size:13px;
  color:var(--muted);
}

.footer {
  text-align:center;
  margin-top:25px;
  color:var(--muted);
  font-size:11px;
}

@media(max-width:550px) {

  body { padding:13px; }

  .grid { grid-template-columns:1fr 1fr; }

  .card { padding:15px; }

  .big { font-size:29px; }

}

</style>
</head>

<body>

<div class="container">

  <div class="header">

    <div>
      <div class="brand">⚡ ENERGY CONTROL</div>
      <div class="subtitle">
        SMART POWER MANAGEMENT SYSTEM
      </div>
    </div>

    <div class="status" id="connection">
      CONNECTED
    </div>

  </div>

  <div class="card">

    <div class="label">Current Power</div>

    <div class="big">
      <span id="power">0.0</span>
      <span class="unit">W</span>
    </div>

    <div class="small">
      Voltage: <span id="voltage">0</span> V
      &nbsp; | &nbsp;
      Current: <span id="current">0</span> A
    </div>

  </div>

  <div class="grid">

    <div class="card">
      <div class="label">Energy Used</div>
      <div class="value">
        <span id="used">0.000</span> Wh
      </div>
      <div class="small">
        Target: <span id="target">-</span>
      </div>
    </div>

    <div class="card">
      <div class="label">Elapsed Time</div>
      <div class="value" id="elapsed">00:00</div>
      <div class="small">
        Target: <span id="targetTime">-</span>
      </div>
    </div>

  </div>

  <div class="card">

    <div class="label">Energy Progress</div>

    <div class="bar">
      <div class="fill" id="progress"></div>
    </div>

    <p class="small" id="percent">0%</p>

    <div class="label">Relay Status</div>

    <div class="value" id="relay">
      OFF
    </div>

  </div>

  <div class="card">

    <h3>⚙️ Control Settings</h3>

    <div class="field">

      <label class="label">Control Mode</label>

      <select id="mode" onchange="updateFields()">

        <option value="1">Energy Limit</option>

        <option value="2">Time Limit</option>

        <option value="3">Energy + Time</option>

      </select>

    </div>

    <div class="field" id="energyField">

      <label class="label">Energy Limit (Wh)</label>

      <input
        type="number"
        id="energyInput"
        min="0.001"
        step="0.001"
        value="15"
      >

    </div>

    <div class="field" id="timeField">

      <label class="label">Time Limit (Minutes)</label>

      <input
        type="number"
        id="timeInput"
        min="1"
        step="1"
        value="30"
      >

    </div>

    <div class="actions">

      <button class="start" onclick="start()">
        ▶ START
      </button>

      <button class="stop" onclick="stop()">
        ■ STOP
      </button>

    </div>

    <p class="small" id="message">
      System Ready
    </p>

  </div>

  <div class="card">

    <h3>📊 Session Summary</h3>

    <div class="summary">

      <div>
        <div class="small">Total Energy</div>
        <div class="value" id="summaryEnergy">0.000 Wh</div>
      </div>

      <div>
        <div class="small">Total Duration</div>
        <div class="value" id="summaryTime">00:00</div>
      </div>

      <div>
        <div class="small">Stop Reason</div>
        <div class="value" id="reason" style="font-size:15px">
          Not Started
        </div>
      </div>

      <div>
        <div class="small">Meter Energy</div>
        <div class="value" id="meterEnergy">0.000 kWh</div>
      </div>

    </div>

  </div>

  <div class="footer">
    ESP32 SMART ENERGY CONTROLLER
    <br>LOCAL ACCESS POINT SYSTEM
  </div>

</div>

<script>

function updateFields() {

  let mode = Number(
    document.getElementById("mode").value
  );

  document.getElementById("energyField").style.display =
    (mode === 1 || mode === 3) ? "block" : "none";

  document.getElementById("timeField").style.display =
    (mode === 2 || mode === 3) ? "block" : "none";

}

function formatTime(ms) {

  let total = Math.floor(ms / 1000);

  let h = Math.floor(total / 3600);

  let m = Math.floor((total % 3600) / 60);

  let s = total % 60;

  return h > 0
    ? String(h).padStart(2,'0') + ':' +
      String(m).padStart(2,'0') + ':' +
      String(s).padStart(2,'0')
    : String(m).padStart(2,'0') + ':' +
      String(s).padStart(2,'0');

}

async function start() {

  let mode = Number(
    document.getElementById("mode").value
  );

  let energy = Number(
    document.getElementById("energyInput").value
  );

  let minutes = Number(
    document.getElementById("timeInput").value
  );

  if (
    (mode === 1 || mode === 3) &&
    (!Number.isFinite(energy) || energy <= 0)
  ) {
    alert("Please enter valid Energy Limit");
    return;
  }

  if (
    (mode === 2 || mode === 3) &&
    (!Number.isInteger(minutes) || minutes < 1)
  ) {
    alert("Please enter valid Time Limit");
    return;
  }

  let body = new URLSearchParams();

  body.append("mode",mode);
  body.append("energy",energy);
  body.append("minutes",minutes);

  try {

    let response = await fetch("/start",{
      method:"POST",
      body:body
    });

    let result = await response.text();

    document.getElementById("message").innerText = result;

    if (!response.ok) {
      alert(result);
    }

    refresh();

  } catch(e) {

    alert("Connection Error");

  }

}

async function stop() {

  try {

    await fetch("/stop",{method:"POST"});

    refresh();

  } catch(e) {

    alert("Connection Error");

  }

}

async function refresh() {

  try {

    let response = await fetch("/status");

    if (!response.ok) throw new Error();

    let d = await response.json();

    document.getElementById("connection").innerText =
      d.valid ? "CONNECTED" : "SENSOR ERROR";

    document.getElementById("power").innerText =
      Number(d.power).toFixed(1);

    document.getElementById("voltage").innerText =
      Number(d.voltage).toFixed(1);

    document.getElementById("current").innerText =
      Number(d.current).toFixed(3);

    document.getElementById("used").innerText =
      Number(d.usedWh).toFixed(3);

    document.getElementById("meterEnergy").innerText =
      Number(d.energy).toFixed(3) + " kWh";

    document.getElementById("elapsed").innerText =
      formatTime(d.elapsedMs);

    document.getElementById("target").innerText =
      d.energyLimit > 0 ? d.energyLimit + " Wh" : "-";

    document.getElementById("targetTime").innerText =
      d.timeLimitMs > 0
      ? (d.timeLimitMs / 60000) + " min"
      : "-";

    let percent = d.energyLimit > 0
      ? Math.min(100,d.usedWh / d.energyLimit * 100)
      : 0;

    document.getElementById("progress").style.width =
      percent + "%";

    document.getElementById("percent").innerText =
      percent.toFixed(1) + "%";

    document.getElementById("relay").innerText =
      d.running ? "ON" : "OFF";

    document.getElementById("relay").style.color =
      d.running ? "#22c55e" : "#ef4444";

    document.getElementById("summaryEnergy").innerText =
      Number(d.usedWh).toFixed(3) + " Wh";

    document.getElementById("summaryTime").innerText =
      formatTime(d.elapsedMs);

    document.getElementById("reason").innerText =
      d.reason;

    if (!d.valid) {
      document.getElementById("connection").innerText =
        "SENSOR ERROR";
    }

  } catch(e) {

    document.getElementById("connection").innerText =
      "DISCONNECTED";

  }

}

updateFields();

setInterval(refresh,1000);

refresh();

</script>

</body>
</html>
)rawliteral";

// =====================================================
// 13. WEB SERVER SETUP
// =====================================================

void setupWebServer() {

  server.on("/", HTTP_GET, []() {

    server.send_P(
      200,
      "text/html",
      INDEX_HTML
    );

  });

  server.on("/status", HTTP_GET, handleStatus);

  server.on("/start", HTTP_POST, handleStart);

  server.on("/stop", HTTP_POST, handleStop);

  server.begin();

}

// =====================================================
// 14. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Relay OFF ก่อนเริ่มระบบ
  digitalWrite(RELAY_PIN, RELAY_OFF_LEVEL);
  pinMode(RELAY_PIN, OUTPUT);
  setRelay(false);

  // Start WiFi Access Point
  WiFi.mode(WIFI_AP);

  WiFi.softAP(
    AP_SSID,
    AP_PASSWORD,
    6,
    0,
    4
  );

  Serial.println();
  Serial.println("===== ESP32 ENERGY CONTROL =====");

  Serial.print("AP SSID: ");
  Serial.println(AP_SSID);

  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  // PZEM logging
  pzem.setLogOutput(&Serial);

  uint8_t address = 0;

  if (pzem.readAddress(address)) {

    Serial.print("PZEM Address: 0x");
    Serial.println(address, HEX);

  } else {

    Serial.println("PZEM Address Read Failed");

  }

  // Start Web Server
  setupWebServer();

  Serial.println("Web Server Started");

}

// =====================================================
// 15. MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  readPZEM();

  checkControlLimits();

  delay(2);

}
