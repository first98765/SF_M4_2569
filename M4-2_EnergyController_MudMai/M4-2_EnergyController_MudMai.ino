
#include <WiFi.h>
#include <WebServer.h>
#include <PZEM004T.h>
#include <math.h>

// ==========================================
// 1. HARDWARE CONFIGURATION
// ==========================================

#define PZEM_RX_PIN 18
#define PZEM_TX_PIN 19

#define RELAY_PIN 13

// Active LOW Relay
#define RELAY_ON  LOW
#define RELAY_OFF HIGH

PZEM004T pzem(SoftSerial, PZEM_RX_PIN, PZEM_TX_PIN);

WebServer server(80);

// ==========================================
// 2. WIFI ACCESS POINT
// ==========================================

const char* AP_SSID = "EnergyController";
const char* AP_PASSWORD = "energy123";

IPAddress localIP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

// ==========================================
// 3. SYSTEM VARIABLES
// ==========================================

enum StopMode {
  POWER_MODE = 0,
  TIME_MODE = 1,
  BOTH_MODE = 2
};

enum RunState {
  IDLE,
  RUNNING,
  FINISHED
};

RunState systemState = IDLE;

StopMode selectedMode = BOTH_MODE;

struct SensorData {
  float voltage = NAN;
  float current = NAN;
  float power = NAN;
  float energy = NAN;
  float frequency = NAN;
  float pf = NAN;
};

SensorData sensor;

bool sensorReady = false;
bool relayState = false;

// Settings
float powerThreshold = 15.0;
unsigned long durationMs = 600000UL;
unsigned long lowPowerSeconds = 5;

// Timing
unsigned long lastReadMs = 0;
unsigned long lastGoodReadMs = 0;
unsigned long startMs = 0;
unsigned long lowPowerStartMs = 0;

// Energy
float startEnergy = 0;
float finalEnergy = 0;
float usedEnergy = 0;

// Summary
String stopReason = "Not started";
unsigned long elapsedMs = 0;

// PZEM polling interval
const unsigned long READ_INTERVAL = 1000;

// Sensor timeout
const unsigned long SENSOR_TIMEOUT = 5000;

// ==========================================
// 4. RELAY CONTROL
// ==========================================

void relayControl(bool state) {

  relayState = state;

  digitalWrite(
    RELAY_PIN,
    state ? RELAY_ON : RELAY_OFF
  );

}

// ==========================================
// 5. ENERGY CALCULATION
// ==========================================

void calculateEnergy() {

  if (!isfinite(sensor.energy)) {
    return;
  }

  float difference = sensor.energy - startEnergy;

  // PZEM energy unit = kWh
  if (difference >= 0) {
    usedEnergy = difference;
  }

}

// ==========================================
// 6. STOP SYSTEM
// ==========================================

void stopSystem(String reason) {

  if (systemState != RUNNING) {
    return;
  }

  // Turn relay OFF first
  relayControl(false);

  elapsedMs = millis() - startMs;

  if (isfinite(sensor.energy)) {
    finalEnergy = sensor.energy;
    calculateEnergy();
  }

  stopReason = reason;

  systemState = FINISHED;

  Serial.println();
  Serial.println("========== SESSION STOP ==========");
  Serial.print("Reason: ");
  Serial.println(stopReason);

  Serial.print("Energy used: ");
  Serial.print(usedEnergy, 3);
  Serial.println(" kWh");

  Serial.print("Elapsed: ");
  Serial.print(elapsedMs / 1000);
  Serial.println(" seconds");

  Serial.println("==================================");

}

// ==========================================
// 7. START SYSTEM
// ==========================================

bool startSystem() {

  if (systemState == RUNNING) {
    return false;
  }

  // Must have fresh PZEM reading
  if (!sensorReady ||
      millis() - lastGoodReadMs > SENSOR_TIMEOUT) {

    return false;
  }

  if (!isfinite(sensor.energy) ||
      !isfinite(sensor.power)) {

    return false;
  }

  // Save initial energy
  startEnergy = sensor.energy;

  finalEnergy = startEnergy;
  usedEnergy = 0;

  elapsedMs = 0;

  startMs = millis();

  lowPowerStartMs = 0;

  stopReason = "Running";

  // Start load
  relayControl(true);

  systemState = RUNNING;

  Serial.println("SYSTEM STARTED");

  return true;

}

// ==========================================
// 8. READ PZEM
// ==========================================

void readPZEM() {

  unsigned long now = millis();

  if (now - lastReadMs < READ_INTERVAL) {
    return;
  }

  lastReadMs = now;

  if (pzem.update()) {

    const PZEM004T::Measurements data =
      pzem.getData();

    sensor.voltage = data.voltage;
    sensor.current = data.current;
    sensor.power = data.power;
    sensor.energy = data.energy;
    sensor.frequency = data.frequency;
    sensor.pf = data.pf;

    if (isfinite(sensor.voltage) &&
        isfinite(sensor.current) &&
        isfinite(sensor.power) &&
        isfinite(sensor.energy)) {

      sensorReady = true;
      lastGoodReadMs = now;

    }

  } else {

    Serial.print("PZEM ERROR: ");
    Serial.println(
      PZEM004T::errorToString(pzem.getLastError())
    );

  }

}

// ==========================================
// 9. AUTOMATIC CONTROL LOGIC
// ==========================================

void checkConditions() {

  if (systemState != RUNNING) {
    return;
  }

  unsigned long now = millis();

  // ----------------------------------------
  // A. SENSOR SAFETY
  // ----------------------------------------

  if (now - lastGoodReadMs > SENSOR_TIMEOUT) {

    stopSystem("Sensor communication lost");
    return;

  }

  // ----------------------------------------
  // B. TIME LIMIT
  // ----------------------------------------

  bool useTime =
    selectedMode == TIME_MODE ||
    selectedMode == BOTH_MODE;

  if (useTime) {

    if (now - startMs >= durationMs) {

      stopSystem("Time limit reached");
      return;

    }

  }

  // ----------------------------------------
  // C. POWER THRESHOLD
  // ----------------------------------------

  bool usePower =
    selectedMode == POWER_MODE ||
    selectedMode == BOTH_MODE;

  if (usePower) {

    if (sensor.power < powerThreshold) {

      if (lowPowerStartMs == 0) {
        lowPowerStartMs = now;
      }

      unsigned long lowDuration =
        now - lowPowerStartMs;

      if (lowDuration >= lowPowerSeconds * 1000UL) {

        stopSystem("Power below threshold");
        return;

      }

    } else {

      // Power returned above threshold
      lowPowerStartMs = 0;

    }

  }

  // Update session energy
  calculateEnergy();

}

// ==========================================
// 10. JSON API
// ==========================================

String jsonFloat(float value, int decimals) {

  if (!isfinite(value)) {
    return "null";
  }

  return String(value, decimals);

}

void handleStatus() {

  unsigned long elapsed = 0;

  if (systemState == RUNNING) {
    elapsed = millis() - startMs;
  } else {
    elapsed = elapsedMs;
  }

  unsigned long remaining = 0;

  if (systemState == RUNNING &&
      (selectedMode == TIME_MODE ||
       selectedMode == BOTH_MODE)) {

    if (elapsed < durationMs) {
      remaining = durationMs - elapsed;
    }

  }

  calculateEnergy();

  String json = "{";

  json += "\"state\":\"";

  if (systemState == RUNNING) {
    json += "RUNNING";
  } else if (systemState == FINISHED) {
    json += "FINISHED";
  } else {
    json += "IDLE";
  }

  json += "\",";

  json += "\"sensorReady\":";
  json += sensorReady ? "true" : "false";
  json += ",";

  json += "\"relay\":";
  json += relayState ? "true" : "false";
  json += ",";

  json += "\"voltage\":";
  json += jsonFloat(sensor.voltage, 1);
  json += ",";

  json += "\"current\":";
  json += jsonFloat(sensor.current, 3);
  json += ",";

  json += "\"power\":";
  json += jsonFloat(sensor.power, 1);
  json += ",";

  json += "\"energy\":";
  json += jsonFloat(sensor.energy, 3);
  json += ",";

  json += "\"usedEnergy\":";
  json += jsonFloat(usedEnergy, 3);
  json += ",";

  json += "\"elapsed\":";
  json += String(elapsed / 1000);
  json += ",";

  json += "\"remaining\":";
  json += String(remaining / 1000);
  json += ",";

  json += "\"threshold\":";
  json += String(powerThreshold, 1);
  json += ",";

  json += "\"duration\":";
  json += String(durationMs / 1000);
  json += ",";

  json += "\"mode\":";
  json += String((int)selectedMode);
  json += ",";

  json += "\"lowSeconds\":";
  json += String(lowPowerSeconds);
  json += ",";

  json += "\"reason\":\"";
  json += stopReason;
  json += "\"";

  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);

}

// ==========================================
// 11. START API
// ==========================================

void handleStart() {

  if (systemState == RUNNING) {

    server.send(409, "application/json",
                "{\"success\":false,\"message\":\"Already running\"}");
    return;

  }

  if (server.hasArg("mode")) {

    int mode = server.arg("mode").toInt();

    if (mode < 0 || mode > 2) {
      server.send(400, "application/json",
                  "{\"success\":false,\"message\":\"Invalid mode\"}");
      return;
    }

    selectedMode = (StopMode)mode;

  }

  if (server.hasArg("threshold")) {

    float value = server.arg("threshold").toFloat();

    if (!isfinite(value) || value <= 0 || value > 25000) {
      server.send(400, "application/json",
                  "{\"success\":false,\"message\":\"Invalid threshold\"}");
      return;
    }

    powerThreshold = value;

  }

  if (server.hasArg("minutes")) {

    float minutes = server.arg("minutes").toFloat();

    if (!isfinite(minutes) || minutes <= 0 ||
        minutes > 1440) {

      server.send(400, "application/json",
                  "{\"success\":false,\"message\":\"Invalid duration\"}");
      return;

    }

    durationMs =
      (unsigned long)(minutes * 60000.0f);

  }

  if (server.hasArg("lowSeconds")) {

    unsigned long seconds =
      strtoul(server.arg("lowSeconds").c_str(), nullptr, 10);

    if (seconds < 1 || seconds > 60) {

      server.send(400, "application/json",
                  "{\"success\":false,\"message\":\"Invalid low power time\"}");
      return;

    }

    lowPowerSeconds = seconds;

  }

  if (startSystem()) {

    server.send(200, "application/json",
                "{\"success\":true}");

  } else {

    server.send(503, "application/json",
                "{\"success\":false,\"message\":\"PZEM unavailable or invalid data\"}");

  }

}

// ==========================================
// 12. STOP API
// ==========================================

void handleStop() {

  if (systemState == RUNNING) {

    stopSystem("Manual stop");

  }

  server.send(200, "application/json",
              "{\"success\":true}");

}

// ==========================================
// 13. RESET API
// ==========================================

void handleReset() {

  if (systemState == RUNNING) {

    server.send(409, "application/json",
                "{\"success\":false,\"message\":\"Stop before reset\"}");
    return;

  }

  systemState = IDLE;

  elapsedMs = 0;
  usedEnergy = 0;

  stopReason = "Not started";

  server.send(200, "application/json",
              "{\"success\":true}");

}

// ==========================================
// 14. WEB DASHBOARD
// ==========================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html lang="en">

<head>

<meta charset="UTF-8">
<meta name="viewport"
content="width=device-width, initial-scale=1.0">

<title>Energy Controller</title>

<style>

:root {
  --bg: #0b1220;
  --card: #172235;
  --text: #edf4ff;
  --muted: #91a4bd;
  --green: #22d69a;
  --blue: #39b9f5;
  --red: #ff6477;
}

* {
  box-sizing: border-box;
}

body {
  margin: 0;
  padding: 20px;
  font-family: Arial, sans-serif;
  background: var(--bg);
  color: var(--text);
}

.container {
  max-width: 1000px;
  margin: auto;
}

header {
  display: flex;
  justify-content: space-between;
  align-items: center;
  margin-bottom: 25px;
}

h1 {
  font-size: 25px;
  margin: 0;
}

.subtitle {
  color: var(--muted);
  font-size: 12px;
  margin-top: 6px;
}

.badge {
  padding: 8px 12px;
  border-radius: 20px;
  background: #174c3c;
  color: var(--green);
  font-size: 12px;
}

.grid {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 12px;
}

.card {
  background: var(--card);
  border: 1px solid #26364d;
  border-radius: 15px;
  padding: 20px;
  margin-bottom: 15px;
}

.label {
  font-size: 12px;
  color: var(--muted);
}

.value {
  font-size: 27px;
  font-weight: bold;
  margin-top: 12px;
}

.blue { color: var(--blue); }
.green { color: var(--green); }

h2 {
  font-size: 17px;
  margin-top: 0;
}

input, select {
  width: 100%;
  padding: 13px;
  margin-top: 8px;
  margin-bottom: 15px;
  border: 1px solid #34465e;
  border-radius: 9px;
  background: #0e192a;
  color: white;
  font-size: 15px;
}

label {
  color: var(--muted);
  font-size: 13px;
}

button {
  border: none;
  border-radius: 9px;
  padding: 14px;
  cursor: pointer;
  font-weight: bold;
  font-size: 14px;
}

.buttons {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
}

.start {
  background: var(--green);
  color: #052719;
}

.stop {
  background: var(--red);
  color: white;
}

.reset {
  background: #34465e;
  color: white;
  width: 100%;
  margin-top: 10px;
}

.progress {
  width: 100%;
  height: 9px;
  background: #33445b;
  border-radius: 10px;
  overflow: hidden;
  margin-top: 15px;
}

.bar {
  height: 100%;
  width: 0%;
  background: var(--green);
  transition: width .4s;
}

.status {
  font-size: 22px;
  font-weight: bold;
  margin: 10px 0;
}

.summary {
  line-height: 2;
  color: var(--muted);
  font-size: 14px;
}

.summary strong {
  color: white;
}

@media(max-width:650px) {
  .grid {
    grid-template-columns: repeat(2, 1fr);
  }

  body {
    padding: 13px;
  }

  .value {
    font-size: 23px;
  }
}

</style>

</head>

<body>

<div class="container">

<header>

<div>
<h1>⚡ Energy Controller</h1>
<div class="subtitle">
ESP32 Smart Energy Management System
</div>
</div>

<div class="badge" id="connection">
CONNECTING
</div>

</header>

<!-- LIVE MONITOR -->

<div class="grid">

<div class="card">
<div class="label">VOLTAGE</div>
<div class="value" id="voltage">-- V</div>
</div>

<div class="card">
<div class="label">CURRENT</div>
<div class="value" id="current">-- A</div>
</div>

<div class="card">
<div class="label">POWER</div>
<div class="value blue" id="power">-- W</div>
</div>

<div class="card">
<div class="label">ENERGY USED</div>
<div class="value green" id="energy">-- kWh</div>
</div>

</div>

<!-- CONTROL PANEL -->

<div class="card">

<h2>⚙ Control Panel</h2>

<label>Operating Mode</label>

<select id="mode">
<option value="0">Power Threshold Only</option>
<option value="1">Time Limit Only</option>
<option value="2" selected>Combined Mode (OR)</option>
</select>

<label>Power Threshold (W)</label>

<input id="threshold"
type="number"
value="15"
min="0.1"
max="25000"
step="0.1">

<label>Duration (Minutes)</label>

<input id="minutes"
type="number"
value="10"
min="0.1"
max="1440"
step="0.1">

<label>Power Below Threshold (Seconds)</label>

<input id="lowSeconds"
type="number"
value="5"
min="1"
max="60">

<div class="buttons">

<button class="start" onclick="startSystem()">
▶ START
</button>

<button class="stop" onclick="stopSystem()">
■ STOP
</button>

</div>

<button class="reset" onclick="resetSystem()">
RESET SUMMARY
</button>

</div>

<!-- STATUS -->

<div class="card">

<h2>📊 Session Status</h2>

<div class="status" id="state">
IDLE
</div>

<div class="summary">

Elapsed Time:
<strong id="elapsed">00:00</strong>

<br>

Remaining Time:
<strong id="remaining">--</strong>

<br>

Relay:
<strong id="relay">OFF</strong>

<br>

Stop Reason:
<strong id="reason">Not started</strong>

</div>

<div class="progress">
<div class="bar" id="progress"></div>
</div>

</div>

<!-- SUMMARY -->

<div class="card">

<h2>📋 Energy Summary</h2>

<div class="summary">

Total Energy:
<strong id="usedEnergy">0.000 kWh</strong>

<br>

Total Energy (Wh):
<strong id="usedWh">0 Wh</strong>

<br>

Total Operating Time:
<strong id="summaryTime">00:00</strong>

<br>

PZEM Status:
<strong id="sensor">WAITING</strong>

</div>

</div>

</div>

<script>

let lastState = "";

function formatTime(seconds) {

  let h = Math.floor(seconds / 3600);

  let m = Math.floor((seconds % 3600) / 60);

  let s = seconds % 60;

  if(h > 0) {
    return String(h).padStart(2,'0') + ':' +
           String(m).padStart(2,'0') + ':' +
           String(s).padStart(2,'0');
  }

  return String(m).padStart(2,'0') + ':' +
         String(s).padStart(2,'0');

}

async function updateDashboard() {

  try {

    const response = await fetch('/api/status',
      {cache:'no-store'});

    if(!response.ok) throw new Error('HTTP error');

    const d = await response.json();

    document.getElementById('connection')
      .innerText = 'ONLINE';

    document.getElementById('voltage').innerText =
      d.voltage === null ? '-- V' :
      d.voltage.toFixed(1) + ' V';

    document.getElementById('current').innerText =
      d.current === null ? '-- A' :
      d.current.toFixed(3) + ' A';

    document.getElementById('power').innerText =
      d.power === null ? '-- W' :
      d.power.toFixed(1) + ' W';

    document.getElementById('energy').innerText =
      d.usedEnergy.toFixed(3) + ' kWh';

    document.getElementById('usedEnergy').innerText =
      d.usedEnergy.toFixed(3) + ' kWh';

    document.getElementById('usedWh').innerText =
      (d.usedEnergy * 1000).toFixed(1) + ' Wh';

    document.getElementById('elapsed').innerText =
      formatTime(d.elapsed);

    document.getElementById('remaining').innerText =
      d.mode === 0 ? '--' : formatTime(d.remaining);

    document.getElementById('summaryTime').innerText =
      formatTime(d.elapsed);

    document.getElementById('state').innerText =
      d.state;

    document.getElementById('relay').innerText =
      d.relay ? 'ON' : 'OFF';

    document.getElementById('reason').innerText =
      d.reason;

    document.getElementById('sensor').innerText =
      d.sensorReady ? 'CONNECTED' : 'DISCONNECTED';

    if(lastState !== d.state) {

      lastState = d.state;

      if(d.state === 'FINISHED') {
        alert('Session completed: ' + d.reason);
      }

    }

    let percent = 0;

    if(d.mode !== 0 && d.duration > 0) {

      percent = Math.min(
        100,
        d.elapsed / d.duration * 100
      );

    }

    document.getElementById('progress')
      .style.width = percent + '%';

  }

  catch(e) {

    document.getElementById('connection')
      .innerText = 'OFFLINE';

  }

}

async function startSystem() {

  const mode =
    document.getElementById('mode').value;

  const threshold =
    document.getElementById('threshold').value;

  const minutes =
    document.getElementById('minutes').value;

  const lowSeconds =
    document.getElementById('lowSeconds').value;

  const params = new URLSearchParams({
    mode,
    threshold,
    minutes,
    lowSeconds
  });

  try {

    const response = await fetch(
      '/api/start?' + params.toString()
    );

    const result = await response.json();

    if(!response.ok) {
      alert(result.message || 'Cannot start system');
      return;
    }

    lastState = '';

    updateDashboard();

  }

  catch(e) {

    alert('Connection error');

  }

}

async function stopSystem() {

  await fetch('/api/stop');

  lastState = '';

  updateDashboard();

}

async function resetSystem() {

  if(!confirm('Reset session summary?')) return;

  const response = await fetch('/api/reset');

  if(!response.ok) {
    alert('Stop the system before resetting.');
    return;
  }

  lastState = '';

  updateDashboard();

}

setInterval(updateDashboard, 1000);

updateDashboard();

</script>

</body>
</html>

)rawliteral";

// ==========================================
// 15. SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  // Relay OFF before initializing other systems
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);

  relayState = false;

  // PZEM log
  pzem.setLogOutput(&Serial);

  Serial.println();
  Serial.println("Starting Energy Controller...");

  // WiFi AP
  WiFi.mode(WIFI_AP);

  WiFi.softAPConfig(
    localIP,
    gateway,
    subnet
  );

  bool apStarted = WiFi.softAP(
    AP_SSID,
    AP_PASSWORD
  );

  if(apStarted) {

    Serial.println("Access Point Started");

    Serial.print("SSID: ");
    Serial.println(AP_SSID);

    Serial.print("IP: ");
    Serial.println(WiFi.softAPIP());

  } else {

    Serial.println("AP START FAILED");

  }

  // Web Server Routes
  server.on("/", HTTP_GET, []() {

    server.sendHeader("Cache-Control", "no-store");

    server.send_P(
      200,
      "text/html",
      INDEX_HTML
    );

  });

  server.on("/api/status", HTTP_GET, handleStatus);

  server.on("/api/start", HTTP_GET, handleStart);

  server.on("/api/stop", HTTP_GET, handleStop);

  server.on("/api/reset", HTTP_GET, handleReset);

  server.begin();

  Serial.println("Web Server Started");

}

// ==========================================
// 16. MAIN LOOP
// ==========================================

void loop() {

  server.handleClient();

  readPZEM();

  checkConditions();

}
