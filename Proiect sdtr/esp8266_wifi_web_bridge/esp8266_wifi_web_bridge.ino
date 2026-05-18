#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <SoftwareSerial.h>

const char *AP_SSID = "STM32_DISTANCE";
const char *AP_PASS = "12345678";

// NodeMCU pins:
// D5/GPIO14 = RX from STM32 TX
// D6/GPIO12 = TX to STM32 RX
SoftwareSerial stm32Serial(D5, D6);
ESP8266WebServer server(80);

String lastLine = "";
String lineBuffer = "";
unsigned long lastLineMillis = 0;

String jsonEscape(const String &value)
{
  String out = "";
  for (size_t i = 0; i < value.length(); i++)
  {
    char c = value[i];
    if (c == '\"')
    {
      out += "\\\"";
    }
    else if (c == '\\')
    {
      out += "\\\\";
    }
    else if ((uint8_t)c >= 32)
    {
      out += c;
    }
  }
  return out;
}

String getField(const String &line, const String &key)
{
  int start = line.indexOf(key + "=");
  if (start < 0)
  {
    return "";
  }

  start += key.length() + 1;
  int end = line.indexOf(';', start);
  if (end < 0)
  {
    end = line.length();
  }

  return line.substring(start, end);
}

void consumeStm32Char(char c)
{
  if (c == '\r')
  {
    return;
  }

  if (c == '\n')
  {
    lineBuffer.trim();
    if (lineBuffer.length() > 0)
    {
      lastLine = lineBuffer;
      lastLineMillis = millis();
    }
    lineBuffer = "";
  }
  else if (lineBuffer.length() < 96)
  {
    lineBuffer += c;
  }
  else
  {
    lineBuffer = "";
  }
}

void readStm32()
{
  while (stm32Serial.available() > 0)
  {
    consumeStm32Char((char)stm32Serial.read());
  }

  while (Serial.available() > 0)
  {
    consumeStm32Char((char)Serial.read());
  }
}

void sendCommandToStm32(const String &cmd)
{
  stm32Serial.print(cmd);
  stm32Serial.print("\r\n");
  Serial.print(cmd);
  Serial.print("\r\n");
}

const char MAIN_PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>STM32 Distance</title>
  <style>
    body { font-family: Arial, sans-serif; margin: 24px; background: #f5f7fb; color: #172033; }
    main { max-width: 760px; margin: 0 auto; }
    h1 { font-size: 28px; margin: 0 0 16px; }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 12px; }
    .card { background: #fff; border: 1px solid #d9e0ea; border-radius: 8px; padding: 16px; }
    .label { color: #5d6b82; font-size: 13px; }
    .value { font-size: 30px; font-weight: 700; margin-top: 6px; }
    .near { color: #b42318; }
    .far { color: #137333; }
    button { border: 0; border-radius: 6px; padding: 10px 14px; margin: 6px 6px 0 0; background: #1d4ed8; color: #fff; font-weight: 700; }
    input { padding: 10px; border: 1px solid #c8d1df; border-radius: 6px; width: 90px; }
    pre { white-space: pre-wrap; word-break: break-word; background: #172033; color: #e8eef8; padding: 12px; border-radius: 8px; }
  </style>
</head>
<body>
  <main>
    <h1>STM32 Distance Monitor</h1>
    <div class="grid">
      <div class="card"><div class="label">Status</div><div id="status" class="value">...</div></div>
      <div class="card"><div class="label">Distanta</div><div id="distance" class="value">...</div></div>
      <div class="card"><div class="label">Prag</div><div id="threshold" class="value">...</div></div>
      <div class="card"><div class="label">Raspuns</div><div id="rt" class="value">...</div></div>
    </div>
    <p>
      <button onclick="sendCmd('STATUS')">STATUS</button>
      <button onclick="sendCmd('STREAM ON')">STREAM ON</button>
      <button onclick="sendCmd('STREAM OFF')">STREAM OFF</button>
    </p>
    <p>
      <input id="thr" type="number" min="2" max="400" value="20">
      <button onclick="sendCmd('THR ' + document.getElementById('thr').value)">Set threshold</button>
    </p>
    <pre id="raw">Astept date...</pre>
  </main>
<script>
async function refresh() {
  try {
    const r = await fetch('/api/status', { cache: 'no-store' });
    const data = await r.json();
    document.getElementById('raw').textContent = data.raw || 'Nu am primit inca linie de la STM32.';
    document.getElementById('status').textContent = data.online ? (data.near === '1' ? 'APROAPE' : 'OK') : 'Astept';
    document.getElementById('status').className = 'value ' + (data.near === '1' ? 'near' : 'far');
    document.getElementById('distance').textContent = data.distance ? data.distance + ' cm' : '...';
    document.getElementById('threshold').textContent = data.threshold ? data.threshold + ' cm' : '...';
    document.getElementById('rt').textContent = data.rt ? data.rt + ' us' : '...';
  } catch (e) {
    document.getElementById('status').textContent = 'Eroare';
  }
}

async function sendCmd(cmd) {
  await fetch('/api/cmd?c=' + encodeURIComponent(cmd), { cache: 'no-store' });
  setTimeout(refresh, 250);
}

setInterval(refresh, 500);
refresh();
</script>
</body>
</html>
)HTML";

void handleRoot()
{
  server.send_P(200, "text/html", MAIN_PAGE);
}

void handleStatus()
{
  readStm32();

  bool online = (lastLine.length() > 0) && ((millis() - lastLineMillis) < 3000);
  String distance = getField(lastLine, "D");
  String echo = getField(lastLine, "E");
  String threshold = getField(lastLine, "T");
  String nearValue = getField(lastLine, "N");
  String rt = getField(lastLine, "RT");

  String json = "{";
  json += "\"online\":";
  json += online ? "true" : "false";
  json += ",\"age_ms\":";
  json += lastLine.length() > 0 ? String(millis() - lastLineMillis) : String(-1);
  json += ",\"raw\":\"" + jsonEscape(lastLine) + "\"";
  json += ",\"distance\":\"" + jsonEscape(distance) + "\"";
  json += ",\"echo\":\"" + jsonEscape(echo) + "\"";
  json += ",\"threshold\":\"" + jsonEscape(threshold) + "\"";
  json += ",\"near\":\"" + jsonEscape(nearValue) + "\"";
  json += ",\"rt\":\"" + jsonEscape(rt) + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

void handleCommand()
{
  String cmd = server.arg("c");
  cmd.trim();

  if (cmd.length() > 0)
  {
    sendCommandToStm32(cmd);
  }

  server.send(200, "application/json", "{\"ok\":true}");
}

void setup()
{
  Serial.begin(9600);
  stm32Serial.begin(9600);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", handleRoot);
  server.on("/api/status", handleStatus);
  server.on("/api/cmd", handleCommand);
  server.begin();

  delay(500);
  sendCommandToStm32("STREAM ON");
}

void loop()
{
  readStm32();
  server.handleClient();
}
