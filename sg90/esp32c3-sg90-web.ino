/*
 * ESP32-C3 (合宙 CORE-ESP32C3) + SG90 舵机 Web 控制
 * ---------------------------------------------------------------
 * 功能:
 *   1. Web 界面: 浏览器打开 http://sg90.local 或设备 IP, 滑杆/按钮控制 0-180°
 *   2. REST API (给 AI / 脚本调用, 返回 JSON):
 *        GET  /api/status                 -> 当前状态
 *        GET  /api/set?angle=90           -> 转到 90°
 *        POST /api/set   {"angle":90}     -> 同上 (也支持表单 angle=90)
 *        GET  /api/relative?delta=10      -> 相对转动 +10°
 *        GET  /api/sweep?on=1 / ?on=0     -> 扫动开/关
 *        POST /api/calibrate {"min_us":500,"max_us":2500}  -> 校准脉宽并存 NVS
 *        POST /api/wifi  {ssid, pass}     -> 改 WiFi 并重启 (也可用 /wifi 页面)
 *        POST /api/reboot                 -> 重启
 *   3. 配网: 首次开机 / 连不上 WiFi 时自动开热点 SG90-Setup (无密码),
 *      手机连上后自动弹出配网页 (captive portal), 或手动打开 192.168.4.1
 *      凭据存 NVS, 掉电不丢. 运行中长按 BOOT(GPIO9) 3 秒清除 WiFi 并重进配网.
 *
 * 接线 (默认信号脚 GPIO4 = 板上 IO04 / 第28脚, 可在下面改):
 *   SG90 橙/黄线 (信号) -> GPIO4
 *   SG90 红线   (电源) -> 外部 5V (不要用 3.3V! 见 README)
 *   SG90 棕/黑线 (地)   -> GND, 且必须与 ESP32 共地
 *
 * 烧录注意 (合宙板专属, 详见 README):
 *   - Flash Mode 必须选 DIO (板子是 2 线 SPI Flash)
 *   - 经典款 (CH343) 先装 CH343 驱动; 简约款 GPIO18/19 是 USB, 别接舵机
 *   - Arduino-ESP32 核心建议 3.x
 */

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>

// ---------------- 可改配置 ----------------
static const int   SERVO_PIN   = 4;        // 舵机信号脚, 避开 8/9/12/13/18/19/20/21
static const char* AP_SSID     = "SG90-Setup";
static const char* MDNS_NAME   = "sg90";   // http://sg90.local
static const char* API_TOKEN   = "";       // 非空则 API 需带 ?key=xxx 或请求头 X-API-Key
// ------------------------------------------

static const int   PWM_FREQ    = 50;       // SG90 标准 50Hz
static const int   PWM_RES     = 14;       // 14bit, 周期 20000us, 分辨率约 1.2us
static const int   BOOT_PIN    = 9;        // BOOT 键

Preferences prefs;
WebServer   server(80);
DNSServer   dns;

String wifiSsid, wifiPass;
int    minUs = 500, maxUs = 2500;          // SG90 常用 500-2500us 对应 0-180°
float  curAngle = 90, tgtAngle = 90;
bool   apMode = false;
bool   sweeping = false;
int    sweepDir = 1;
unsigned long lastStepMs = 0, bootPressMs = 0;

// ---------- 舵机 PWM (兼容 Arduino-ESP32 2.x / 3.x) ----------
void servoAttach() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(SERVO_PIN, 0);
#endif
}
void servoWriteAngle(float angle) {
  angle = constrain(angle, 0, 180);
  uint32_t pulse = minUs + (uint32_t)((maxUs - minUs) * angle / 180.0f);
  uint32_t duty  = pulse * ((1UL << PWM_RES) - 1) / 20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(0, duty);
#endif
}

// ---------- 工具 ----------
bool checkAuth() {
  if (strlen(API_TOKEN) == 0) return true;
  if (server.hasHeader("X-API-Key") && server.header("X-API-Key") == API_TOKEN) return true;
  if (server.hasArg("key") && server.arg("key") == API_TOKEN) return true;
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
  return false;
}
void sendJson(int code, const String& body) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}
String statusJson() {
  String s = "{";
  s += "\"ok\":true";
  s += ",\"angle\":" + String(tgtAngle, 0);
  s += ",\"current\":" + String(curAngle, 1);
  s += ",\"min_us\":" + String(minUs);
  s += ",\"max_us\":" + String(maxUs);
  s += ",\"pin\":" + String(SERVO_PIN);
  s += ",\"sweep\":" + String(sweeping ? "true" : "false");
  s += ",\"mode\":\"" + String(apMode ? "AP" : "STA") + "\"";
  s += ",\"ssid\":\"" + (apMode ? String(AP_SSID) : wifiSsid) + "\"";
  s += ",\"ip\":\"" + (apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\"";
  s += ",\"rssi\":" + String(apMode ? 0 : WiFi.RSSI());
  s += "}";
  return s;
}
void setAngle(float a, bool save = true) {
  tgtAngle = constrain(a, 0, 180);
  sweeping = false;
  if (save) prefs.putInt("angle", (int)tgtAngle);
}
// 从 JSON 或表单里取一个数值字段 (极简解析, 够 AI/表单两种来源用)
bool getNum(const String& name, float& out) {
  if (server.hasArg(name)) { out = server.arg(name).toFloat(); return true; }
  String body = server.arg("plain");
  int i = body.indexOf("\"" + name + "\"");
  if (i < 0) return false;
  int c = body.indexOf(':', i);
  if (c < 0) return false;
  out = body.substring(c + 1).toFloat();
  return true;
}
String getStr(const String& name) {
  if (server.hasArg(name)) return server.arg(name);
  String body = server.arg("plain");
  int i = body.indexOf("\"" + name + "\"");
  if (i < 0) return "";
  int c = body.indexOf(':', i);
  int q1 = body.indexOf('"', c);
  int q2 = body.indexOf('"', q1 + 1);
  if (q1 < 0 || q2 < 0) return "";
  return body.substring(q1 + 1, q2);
}

// ---------- 页面 ----------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SG90 控制</title>
<style>
body{font-family:system-ui,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}
#ang{font-size:56px;text-align:center;margin:8px 0}
input[type=range]{width:100%;height:40px}
.row{display:flex;gap:8px;flex-wrap:wrap;justify-content:center;margin:10px 0}
button{padding:10px 16px;font-size:16px;border:1px solid #888;border-radius:8px;background:#f4f4f4}
a{color:#06c} small{color:#666}
</style></head><body>
<h2>SG90 舵机</h2>
<div id="ang">--°</div>
<input type="range" id="s" min="0" max="180" step="1" value="90">
<div class="row">
<button onclick="go(0)">0°</button><button onclick="go(45)">45°</button>
<button onclick="go(90)">90°</button><button onclick="go(135)">135°</button>
<button onclick="go(180)">180°</button></div>
<div class="row">
<button onclick="rel(-10)">-10°</button><button onclick="rel(10)">+10°</button>
<button id="sw" onclick="sweep()">开始扫动</button></div>
<p><small id="st">连接中…</small></p>
<p><a href="/wifi">WiFi 设置</a></p>
<script>
const $=id=>document.getElementById(id);
async function go(a){await fetch('/api/set?angle='+a);poll();}
async function rel(d){await fetch('/api/relative?delta='+d);poll();}
let sw=false;
async function sweep(){sw=!sw;await fetch('/api/sweep?on='+(sw?1:0));$('sw').textContent=sw?'停止扫动':'开始扫动';}
$('s').addEventListener('input',e=>{$('ang').textContent=e.target.value+'°';});
$('s').addEventListener('change',e=>go(e.target.value));
async function poll(){try{const j=await (await fetch('/api/status')).json();
$('ang').textContent=Math.round(j.angle)+'°';$('s').value=j.angle;
$('st').textContent='IP '+j.ip+' · RSSI '+j.rssi+' dBm · 模式 '+j.mode;}catch(e){$('st').textContent='离线';}}
poll();setInterval(poll,2000);
</script></body></html>
)HTML";

String wifiPage() {
  String opts;
  int n = WiFi.scanNetworks();
  for (int i = 0; i < n; i++) opts += "<option>" + WiFi.SSID(i) + "</option>";
  String h = "<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>WiFi 设置</title>"
    "<style>body{font-family:system-ui,sans-serif;max-width:420px;margin:24px auto;padding:0 16px}"
    "input,select{width:100%;padding:10px;margin:6px 0 14px;box-sizing:border-box}"
    "button{padding:10px 20px;font-size:16px}</style></head><body>"
    "<h2>WiFi 设置</h2><form method=\"POST\" action=\"/wifi\">"
    "<label>WiFi 名称 (可从列表选或手填)</label>"
    "<input name=\"ssid\" list=\"nets\" value=\"" + wifiSsid + "\"><datalist id=\"nets\">" + opts + "</datalist>"
    "<label>密码</label><input name=\"pass\" type=\"password\">"
    "<button>保存并重启</button></form>"
    "<p>当前模式: " + String(apMode ? "配网热点 AP" : "已连接 STA") + "</p>"
    "<p><a href=\"/\">返回控制页</a></p></body></html>";
  return h;
}

// ---------- 路由 ----------
void setupRoutes() {
  const char* hdrs[] = {"X-API-Key"};
  server.collectHeaders(hdrs, 1);
  server.on("/", HTTP_GET, []() { server.send(200, "text/html", INDEX_HTML); });
  server.on("/wifi", HTTP_GET, []() { server.send(200, "text/html", wifiPage()); });
  server.on("/wifi", HTTP_POST, []() {
    String ssid = getStr("ssid"), pass = getStr("pass");
    if (ssid.length() == 0) { server.send(400, "text/plain", "SSID empty"); return; }
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    server.send(200, "text/html", "<meta charset=utf-8>已保存, 正在重启…");
    delay(500); ESP.restart();
  });

  server.on("/api/status", HTTP_GET, []() { if (checkAuth()) sendJson(200, statusJson()); });
  server.on("/api/set", HTTP_ANY, []() {
    if (!checkAuth()) return;
    float a; if (!getNum("angle", a)) { sendJson(400, "{\"ok\":false,\"error\":\"need angle\"}"); return; }
    setAngle(a); sendJson(200, statusJson());
  });
  server.on("/api/relative", HTTP_ANY, []() {
    if (!checkAuth()) return;
    float d; if (!getNum("delta", d)) { sendJson(400, "{\"ok\":false,\"error\":\"need delta\"}"); return; }
    setAngle(tgtAngle + d); sendJson(200, statusJson());
  });
  server.on("/api/sweep", HTTP_ANY, []() {
    if (!checkAuth()) return;
    float on; sweeping = (getNum("on", on) && on > 0);
    sendJson(200, statusJson());
  });
  server.on("/api/calibrate", HTTP_POST, []() {
    if (!checkAuth()) return;
    float v;
    if (getNum("min_us", v)) { minUs = (int)v; prefs.putInt("min_us", minUs); }
    if (getNum("max_us", v)) { maxUs = (int)v; prefs.putInt("max_us", maxUs); }
    servoWriteAngle(curAngle);
    sendJson(200, statusJson());
  });
  server.on("/api/wifi", HTTP_POST, []() {
    if (!checkAuth()) return;
    String ssid = getStr("ssid"), pass = getStr("pass");
    if (ssid.length() == 0) { sendJson(400, "{\"ok\":false,\"error\":\"need ssid\"}"); return; }
    prefs.putString("ssid", ssid); prefs.putString("pass", pass);
    sendJson(200, "{\"ok\":true,\"msg\":\"saved, rebooting\"}");
    delay(500); ESP.restart();
  });
  server.on("/api/reboot", HTTP_POST, []() {
    if (!checkAuth()) return;
    sendJson(200, "{\"ok\":true}"); delay(300); ESP.restart();
  });
  server.onNotFound([]() {
    if (apMode) { // captive portal: 任何未知地址都跳到配网页
      server.sendHeader("Location", "http://192.168.4.1/wifi", true);
      server.send(302, "text/plain", "");
    } else {
      sendJson(404, "{\"ok\":false,\"error\":\"not found\"}");
    }
  });
}

void startAP() {
  apMode = true;
  WiFi.mode(WIFI_AP_STA);  // AP_STA 让配网页能扫描周围 WiFi 列表
  WiFi.softAP(AP_SSID);
  dns.start(53, "*", WiFi.softAPIP());
  Serial.printf("AP mode: connect to %s, open http://192.168.4.1\n", AP_SSID);
}

void setup() {
  Serial.begin(115200);
  pinMode(BOOT_PIN, INPUT_PULLUP);

  prefs.begin("sg90", false);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  minUs = prefs.getInt("min_us", 500);
  maxUs = prefs.getInt("max_us", 2500);
  curAngle = tgtAngle = prefs.getInt("angle", 90);

  servoAttach();
  servoWriteAngle(curAngle);

  if (wifiSsid.length() == 0) {
    startAP();
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    unsigned long t = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) delay(250);
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("WiFi OK, IP=%s, http://%s.local\n",
                    WiFi.localIP().toString().c_str(), MDNS_NAME);
      MDNS.begin(MDNS_NAME);
      MDNS.addService("http", "tcp", 80);
    } else {
      Serial.println("STA failed, fallback to AP for re-config");
      startAP();   // 不删凭据, 只是开热点让你改
    }
  }
  setupRoutes();
  server.begin();
}

void loop() {
  if (apMode) dns.processNextRequest();
  server.handleClient();

  // 平滑转动: 每 15ms 向目标走 1.5° (约 100°/s), 避免 SG90 猛冲抖动/掉压
  if (millis() - lastStepMs >= 15) {
    lastStepMs = millis();
    if (sweeping) {
      tgtAngle += sweepDir * 1.5f;
      if (tgtAngle >= 180) { tgtAngle = 180; sweepDir = -1; }
      if (tgtAngle <= 0)   { tgtAngle = 0;   sweepDir = 1; }
      curAngle = tgtAngle;
      servoWriteAngle(curAngle);
    } else if (fabs(curAngle - tgtAngle) > 0.1f) {
      float step = constrain(tgtAngle - curAngle, -1.5f, 1.5f);
      curAngle += step;
      servoWriteAngle(curAngle);
    }
  }

  // 长按 BOOT 3 秒: 清 WiFi 凭据并重启进配网 (注意: 上电瞬间别按, 会进下载模式)
  if (digitalRead(BOOT_PIN) == LOW) {
    if (bootPressMs == 0) bootPressMs = millis();
    else if (millis() - bootPressMs > 3000) {
      prefs.remove("ssid"); prefs.remove("pass");
      ESP.restart();
    }
  } else bootPressMs = 0;
}
