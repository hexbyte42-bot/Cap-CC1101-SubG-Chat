/*
 * ESP32-C3 (合宙 CORE-ESP32C3) + SG90 —— ESP-IDF 原生版
 * 功能与 Arduino 版一致: 热点配网 (captive portal + DNS) / Web 控制页 /
 * REST JSON API 供 AI 调用 / NVS 存凭据与校准 / mDNS sg90.local
 *
 * 接线: SG90 信号 -> GPIO4; 红线 -> 外部 5V; 棕线 -> GND 并与板子共地.
 * 烧录: idf.py -p <PORT> flash monitor   或用 esptool 刷 merged bin (见上级 README)
 */
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "cJSON.h"
#include "mdns.h"
#include "dns_server.h"
#include <strings.h>
#include "cc1101.h"

static const char *TAG = "sg90";
#define FW_VERSION "1.4.5"   /* 交付包命名与 /api/status 的 fw 字段都用它 */

/* ---------------- 可改配置 ---------------- */
#define SERVO_GPIO      4
#define BOOT_GPIO       9
#define AP_SSID         "SG90-Setup"
#define MDNS_NAME       "sg90"
#define BOOT_ANGLE      0         /* 每次上电/重启固定回 0 度, 不恢复上次角度 */
#define API_TOKEN       ""        /* 非空则 API 需 ?key=xxx 或 X-API-Key 头 */
/* ------------------------------------------ */

static nvs_handle_t s_nvs;
static char s_ssid[33] = "", s_pass[65] = "";
static int  s_min_us = 500, s_max_us = 2500;
static volatile float s_cur = BOOT_ANGLE, s_tgt = BOOT_ANGLE;
static volatile bool  s_sweep = false, s_ap_mode = false;

/* 自定义动作: 转到目标 -> 到位后停留 -> 返回恢复角 */
enum pulse_stage {
    PULSE_IDLE = 0,
    PULSE_MOVING,
    PULSE_HOLDING,
    PULSE_RETURNING,
};
static volatile bool     s_pulse_active = false;
static volatile int      s_pulse_stage = PULSE_IDLE;
static volatile float    s_pulse_target = BOOT_ANGLE, s_pulse_return = BOOT_ANGLE;
static volatile uint32_t s_pulse_hold_ms = 1000;
static volatile int64_t  s_pulse_deadline_ms = 0;
static volatile bool     s_pulse_save_return = false;
static esp_netif_t *s_sta_netif = NULL, *s_ap_netif = NULL;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
static EventGroupHandle_t s_wifi_eg;
static int s_retry = 0;

/* ================= 舵机 (LEDC 50Hz) ================= */
static void servo_write(float angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint32_t pulse = s_min_us + (uint32_t)((s_max_us - s_min_us) * angle / 180.0f);
    uint32_t duty = pulse * ((1UL << LEDC_TIMER_14_BIT) - 1) / 20000UL;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void servo_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .freq_hz = 50,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&t);
    ledc_channel_config_t c = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = SERVO_GPIO,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&c);
    servo_write(s_cur);
}

static float clamp_angle(float a)
{
    if (a < 0) return 0;
    if (a > 180) return 180;
    return a;
}

static void cancel_pulse(void)
{
    s_pulse_active = false;
    s_pulse_stage = PULSE_IDLE;
    s_pulse_deadline_ms = 0;
}

static void set_angle(float a, bool save)
{
    cancel_pulse();
    s_tgt = clamp_angle(a);
    s_sweep = false;
    if (save) {
        nvs_set_i32(s_nvs, "angle", (int32_t)s_tgt);
        nvs_commit(s_nvs);
    }
}

static float base_angle(void)
{
    return s_pulse_active ? s_pulse_return : s_tgt;
}

static void start_pulse(float target, float return_angle, uint32_t hold_ms, bool save_return)
{
    s_pulse_target = clamp_angle(target);
    s_pulse_return = clamp_angle(return_angle);
    s_pulse_hold_ms = hold_ms;
    s_pulse_save_return = save_return;
    s_pulse_deadline_ms = 0;
    s_sweep = false;
    s_pulse_active = true;
    s_pulse_stage = PULSE_MOVING;
    s_tgt = s_pulse_target;
}

/* 平滑转动 + 扫动 + BOOT 长按清网 */
static void servo_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BOOT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
    int sweep_dir = 1;
    int64_t press_since = -1;
    while (1) {
        if (s_pulse_active) {
            int64_t now_ms = esp_timer_get_time() / 1000;
            if (s_pulse_stage == PULSE_HOLDING) {
                if (now_ms >= s_pulse_deadline_ms) {
                    s_tgt = s_pulse_return;
                    s_pulse_stage = PULSE_RETURNING;
                }
            } else if (fabsf(s_cur - s_tgt) > 0.1f) {
                float d = s_tgt - s_cur;
                if (d > 1.5f) d = 1.5f;
                if (d < -1.5f) d = -1.5f;
                s_cur += d;
                servo_write(s_cur);
            } else {
                s_cur = s_tgt;
                servo_write(s_cur);
                if (s_pulse_stage == PULSE_MOVING) {
                    if (s_pulse_hold_ms == 0) {
                        s_tgt = s_pulse_return;
                        s_pulse_stage = PULSE_RETURNING;
                    } else {
                        /* 停留时间从真正到位后开始计算, 不含转动耗时 */
                        s_pulse_deadline_ms = now_ms + s_pulse_hold_ms;
                        s_pulse_stage = PULSE_HOLDING;
                    }
                } else if (s_pulse_stage == PULSE_RETURNING) {
                    bool save_return = s_pulse_save_return;
                    float return_angle = s_pulse_return;
                    cancel_pulse();
                    if (save_return) {
                        nvs_set_i32(s_nvs, "angle", (int32_t)return_angle);
                        nvs_commit(s_nvs);
                    }
                }
            }
        } else if (s_sweep) {
            float a = s_tgt + sweep_dir * 1.5f;
            if (a >= 180) { a = 180; sweep_dir = -1; }
            if (a <= 0)   { a = 0;   sweep_dir = 1; }
            s_tgt = a; s_cur = a;
            servo_write(a);
        } else if (fabsf(s_cur - s_tgt) > 0.1f) {
            float d = s_tgt - s_cur;
            if (d > 1.5f) d = 1.5f;
            if (d < -1.5f) d = -1.5f;
            s_cur += d;
            servo_write(s_cur);
        }
        if (gpio_get_level(BOOT_GPIO) == 0) {
            if (press_since < 0) press_since = esp_timer_get_time() / 1000;
            else if (esp_timer_get_time() / 1000 - press_since > 3000) {
                ESP_LOGW(TAG, "BOOT long press: clear WiFi and restart");
                nvs_erase_key(s_nvs, "ssid");
                nvs_erase_key(s_nvs, "pass");
                nvs_commit(s_nvs);
                esp_restart();
            }
        } else press_since = -1;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

/* ================= HTTP 工具 ================= */
static bool check_auth(httpd_req_t *req)
{
    if (strlen(API_TOKEN) == 0) return true;
    char hdr[64] = "";
    if (httpd_req_get_hdr_value_str(req, "X-API-Key", hdr, sizeof(hdr)) == ESP_OK
        && strcmp(hdr, API_TOKEN) == 0) return true;
    char query[128] = "", val[64] = "";
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK
        && httpd_query_key_value(query, "key", val, sizeof(val)) == ESP_OK
        && strcmp(val, API_TOKEN) == 0) return true;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "{\"ok\":false,\"error\":\"unauthorized\"}");
    return false;
}

static esp_err_t send_json(httpd_req_t *req, const char *body)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

static const char *pulse_stage_name(void)
{
    switch (s_pulse_stage) {
        case PULSE_MOVING: return "moving";
        case PULSE_HOLDING: return "holding";
        case PULSE_RETURNING: return "returning";
        default: return "idle";
    }
}

static uint32_t pulse_remaining_ms(void)
{
    if (!s_pulse_active) return 0;
    if (s_pulse_stage == PULSE_MOVING || s_pulse_stage == PULSE_RETURNING) return s_pulse_hold_ms;
    if (s_pulse_stage != PULSE_HOLDING) return 0;
    int64_t left = s_pulse_deadline_ms - esp_timer_get_time() / 1000;
    return left > 0 ? (uint32_t)left : 0;
}

static void status_json(char *buf, size_t len)
{
    char ip[16] = "0.0.0.0";
    esp_netif_ip_info_t info;
    esp_netif_t *nif = s_ap_mode ? s_ap_netif : s_sta_netif;
    if (nif && esp_netif_get_ip_info(nif, &info) == ESP_OK) {
        esp_ip4addr_ntoa(&info.ip, ip, sizeof(ip));
    }
    int rssi = 0;
    if (!s_ap_mode) {
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
    }
    snprintf(buf, len,
        "{\"ok\":true,\"fw\":\"" FW_VERSION "\",\"angle\":%.0f,\"current\":%.1f,\"min_us\":%d,\"max_us\":%d,"
        "\"pin\":%d,\"sweep\":%s,\"mode\":\"%s\",\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
        "\"pulse\":{\"active\":%s,\"stage\":\"%s\",\"target\":%.1f,\"return_angle\":%.1f,"
        "\"hold_ms\":%lu,\"remaining_ms\":%lu}}",
        s_tgt, s_cur, s_min_us, s_max_us, SERVO_GPIO,
        s_sweep ? "true" : "false", s_ap_mode ? "AP" : "STA",
        s_ap_mode ? AP_SSID : s_ssid, ip, rssi,
        s_pulse_active ? "true" : "false", pulse_stage_name(), s_pulse_target,
        s_pulse_return, (unsigned long)s_pulse_hold_ms,
        (unsigned long)pulse_remaining_ms());
}

/* 读 POST body (上限 1023 字节), 调用方 free */
static char *read_body(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0 || len > 1023) return NULL;
    char *buf = malloc(len + 1);
    if (!buf) return NULL;
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, buf + got, len - got);
        if (r <= 0) { free(buf); return NULL; }
        got += r;
    }
    buf[len] = 0;
    return buf;
}

static void url_decode(char *s)
{
    char *r = s, *w = s;
    while (*r) {
        if (*r == '%' && r[1] && r[2]) {
            char h[3] = {r[1], r[2], 0};
            *w++ = (char)strtol(h, NULL, 16);
            r += 3;
        } else if (*r == '+') { *w++ = ' '; r++; }
        else *w++ = *r++;
    }
    *w = 0;
}

/* 从 query / JSON body / 表单 body 里取字符串字段; 返回是否取到, out 已解码 */
static bool get_str_param(httpd_req_t *req, const char *body, const char *name, char *out, size_t outlen)
{
    char query[256] = "";
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK
        && httpd_query_key_value(query, name, out, outlen) == ESP_OK) {
        url_decode(out);
        return true;
    }
    if (!body) return false;
    if (body[0] == '{') {
        cJSON *j = cJSON_Parse(body);
        if (j) {
            cJSON *v = cJSON_GetObjectItem(j, name);
            bool ok = cJSON_IsString(v);
            if (ok) strlcpy(out, v->valuestring, outlen);
            cJSON_Delete(j);
            return ok;
        }
        return false;
    }
    /* urlencoded 表单 */
    char pat[40];
    snprintf(pat, sizeof(pat), "%s=", name);
    const char *p = strstr(body, pat);
    if (!p) return false;
    p += strlen(pat);
    size_t i = 0;
    while (*p && *p != '&' && i < outlen - 1) out[i++] = *p++;
    out[i] = 0;
    url_decode(out);
    return true;
}

static bool get_num_param(httpd_req_t *req, const char *body, const char *name, float *out)
{
    char tmp[32];
    if (!get_str_param(req, body, name, tmp, sizeof(tmp))) {
        if (body && body[0] == '{') {
            cJSON *j = cJSON_Parse(body);
            if (j) {
                cJSON *v = cJSON_GetObjectItem(j, name);
                bool ok = cJSON_IsNumber(v);
                if (ok) *out = (float)v->valuedouble;
                cJSON_Delete(j);
                return ok;
            }
        }
        return false;
    }
    *out = strtof(tmp, NULL);
    return true;
}

static void restart_later(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(600));
    esp_restart();
}

/* ================= 页面 ================= */
static const char INDEX_HTML[] =
"<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>SG90 控制</title><style>"
"body{font-family:system-ui,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}"
"#ang{font-size:56px;text-align:center;margin:8px 0}"
"input[type=range]{width:100%;height:40px}"
".row{display:flex;gap:8px;flex-wrap:wrap;justify-content:center;margin:10px 0}"
"button{padding:10px 16px;font-size:16px;border:1px solid #888;border-radius:8px;background:#f4f4f4}"
".panel{border:1px solid #ccc;border-radius:10px;padding:14px;margin:18px 0}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}"
"label{font-size:14px;color:#444} input,select{width:100%;padding:9px;margin-top:4px;box-sizing:border-box;font-size:16px}"
".wide{grid-column:1/-1} a{color:#06c} small{color:#666}</style></head><body>"
"<h2>SG90 舵机</h2><div id=\"ang\">--°</div>"
"<input type=\"range\" id=\"s\" min=\"0\" max=\"180\" step=\"1\" value=\"0\">"
"<div class=\"row\"><button onclick=\"go(0)\">0°</button><button onclick=\"go(45)\">45°</button>"
"<button onclick=\"go(90)\">90°</button><button onclick=\"go(135)\">135°</button>"
"<button onclick=\"go(180)\">180°</button></div>"
"<div class=\"row\"><button onclick=\"rel(-10)\">-10°</button><button onclick=\"rel(10)\">+10°</button>"
"<button id=\"sw\" onclick=\"sweep()\">开始扫动</button></div>"
"<div class=\"panel\"><h3>自定义动作：转过去 → 停留 → 恢复</h3>"
"<div class=\"grid\">"
"<label>转动方式<select id=\"pm\"><option value=\"delta\">相对当前角</option><option value=\"angle\">到绝对角度</option></select></label>"
"<label>角度（°）<input id=\"pa\" type=\"number\" value=\"8\" min=\"-180\" max=\"180\" step=\"1\"></label>"
"<label>停留时间（ms）<input id=\"ph\" type=\"number\" value=\"1000\" min=\"0\" max=\"3600000\" step=\"50\"></label>"
"<label>恢复方式<select id=\"prm\"><option value=\"previous\">恢复到动作前位置</option><option value=\"custom\">恢复到指定角度</option></select></label>"
"<label class=\"wide\">恢复角度（°）<input id=\"pra\" type=\"number\" value=\"90\" min=\"0\" max=\"180\" step=\"1\"></label>"
"<button class=\"wide\" onclick=\"pulse()\">执行自定义动作</button>"
"</div><p><small id=\"ps\">例：相对转动 +8°，到位后停留 1000 ms，再恢复到动作前位置。相对角度可填负数。</small></p></div>"
"<div class=\"panel\"><h3>CC1101 · 433MHz 收发</h3>"
"<p><small id=\"cci\">检测中…</small></p>"
"<div class=\"grid\">"
"<label>频率（MHz）<input id=\"cf\" type=\"number\" value=\"433.92\" step=\"0.01\" min=\"300\" max=\"928\"></label>"
"<label>功率（dBm）<input id=\"cp\" type=\"number\" value=\"10\" step=\"1\" min=\"-30\" max=\"12\"></label>"
"<label>调制<select id=\"cm\"><option value=\"1\">GFSK</option><option value=\"0\">2-FSK</option><option value=\"2\">ASK/OOK</option><option value=\"3\">4-FSK</option><option value=\"4\">MSK</option></select></label>"
"<button onclick=\"ccfg()\">应用配置</button>"
"<label class=\"wide\">发送内容（文本，或勾选 HEX 后填如 01ABFF）<input id=\"ct\" type=\"text\"></label>"
"<label><input id=\"chx\" type=\"checkbox\" style=\"width:auto\"> HEX 格式</label>"
"<button onclick=\"ctx()\">发送</button>"
"</div><p><small id=\"ctst\"></small></p>"
"<pre id=\"crx\" style=\"text-align:left;white-space:pre-wrap;word-break:break-all;background:#f7f7f7;padding:8px;border-radius:6px\">接收：（暂无）</pre>"
"<div class=\"row\"><button onclick=\"ccmode('packet')\">数据包模式</button><button onclick=\"ccmode('remote')\">遥控模式（学码）</button><button onclick=\"ccmode('chat')\">聊天模式</button></div>"
"<p><small id=\"crc\">遥控模式下，把 433 遥控器对着模块按住约 1 秒，学到的码会显示在这里。滚动码遥控（如多数汽车钥匙）学了也重放不了。</small></p>"
"<div class=\"row\"><button onclick=\"ccreplay()\">重放上次捕获</button></div>"
"<div class=\"grid\">"
"<label>编码（hex）<input id=\"ccd\" type=\"text\" placeholder=\"如 0x123456\"></label>"
"<label>位数<input id=\"cbt\" type=\"number\" value=\"24\" min=\"4\" max=\"32\"></label>"
"<label>基准脉宽（µs）<input id=\"cbu\" type=\"number\" value=\"350\" min=\"50\" max=\"2000\"></label>"
"<label>重复帧<input id=\"crp\" type=\"number\" value=\"4\" min=\"1\" max=\"16\"></label>"
"<button class=\"wide\" onclick=\"cccode()\">按编码发送</button>"
"</div><pre id=\"ctm\" style=\"text-align:left;white-space:pre-wrap;word-break:break-all;background:#f7f7f7;padding:8px;border-radius:6px\">原始时序：（无）</pre>"
"<p><small>聊天模式与 CardputerZero 的 Cap-CC1101-SubG-Chat 应用互通（频率须与应用里选的一致，433 模块用 433.92MHz）。</small></p>"
"<div class=\"grid\">"
"<label>本机名字（≤10 字符）<input id=\"cnm\" type=\"text\" value=\"ESP32C3\" maxlength=\"10\"></label>"
"<button onclick=\"ccname()\">保存名字</button>"
"<label class=\"wide\">消息（英文/数字 ≤56 字节）<input id=\"cmsg\" type=\"text\" maxlength=\"56\"></label>"
"<button class=\"wide\" onclick=\"ccsend()\">发送消息</button>"
"</div><p><small id=\"cout\">发件状态：—</small></p>"
"<pre id=\"cin\" style=\"text-align:left;white-space:pre-wrap;word-break:break-all;background:#f7f7f7;padding:8px;border-radius:6px\">聊天收件箱：（暂无）</pre></div>"
"<p><small id=\"st\">连接中…</small></p><p><a href=\"/wifi\">WiFi 设置</a></p>"
"<script>const $=id=>document.getElementById(id);"
"async function go(a){await fetch('/api/set?angle='+a);poll();}"
"async function rel(d){await fetch('/api/relative?delta='+d);poll();}"
"let sw=false;async function sweep(){sw=!sw;await fetch('/api/sweep?on='+(sw?1:0));"
"$('sw').textContent=sw?'停止扫动':'开始扫动';}"
"async function pulse(){let q=$('pm').value+'=' + encodeURIComponent($('pa').value);"
"q+='&hold_ms='+Math.round(parseFloat($('ph').value||0));"
"if($('prm').value==='custom')q+='&return_angle='+encodeURIComponent($('pra').value);"
"await fetch('/api/pulse?'+q);poll();}"
"$('s').addEventListener('input',e=>{$('ang').textContent=e.target.value+'°';});"
"$('s').addEventListener('change',e=>go(e.target.value));"
"async function poll(){try{const j=await (await fetch('/api/status')).json();"
"$('ang').textContent=Math.round(j.angle)+'°';$('s').value=j.angle;"
"$('st').textContent='IP '+j.ip+' · RSSI '+j.rssi+' dBm · 模式 '+j.mode+' · v'+(j.fw||'?');"
"if(j.pulse&&j.pulse.active){$('ps').textContent='动作中：'+j.pulse.stage+'，目标 '+j.pulse.target+'°，恢复到 '+j.pulse.return_angle+'°，停留剩余 '+j.pulse.remaining_ms+' ms';}"
"}catch(e){$('st').textContent='离线';}}"
"async function ccfg(){let q='freq_mhz=' + $('cf').value + '&power_dbm=' + $('cp').value + '&mod=' + $('cm').value;"
"let j=await (await fetch('/api/cc1101/config?' + q)).json();ccshow(j);}"
"async function ctx(){let v=$('ct').value;let q=$('chx').checked?('hex=' + encodeURIComponent(v)):('text=' + encodeURIComponent(v));"
"let j=await (await fetch('/api/cc1101/tx?' + q)).json();$('ctst').textContent=j.ok?('已发送 ' + j.sent + ' 字节'):('发送失败：' + (j.error || ''));}"
"function ccshow(j){if(!j.present){$('cci').textContent='未检测到 CC1101 模块（检查接线/3.3V 供电）';return;}"
"$('cci').textContent='已连接 · ' + j.freq_mhz.toFixed(2) + ' MHz · ' + j.modulation_name + ' · ' + j.power_dbm + ' dBm · RSSI ' + j.rssi_dbm + ' dBm · ' + (j.rx_on ? '监听中' : '已停听');"
"if(!window._ccl){window._ccl=1;$('cf').value=j.freq_mhz;$('cp').value=j.power_dbm;$('cm').value=j.modulation;}"
"$('cci').textContent+=' · ' + (j.mode==='remote' ? '遥控模式' : (j.mode==='chat' ? '聊天模式（SubG-Chat）' : '数据包模式'));"
"if(j.chat_name&&!window._cnl){window._cnl=1;$('cnm').value=j.chat_name;}}"
"async function ccmode(m){let j=await (await fetch('/api/cc1101/config?mode=' + m)).json();ccshow(j);}"
"async function ccreplay(){let j=await (await fetch('/api/cc1101/remote/tx?replay=1')).json();$('crc').textContent=j.ok?'已重放上次捕获':('重放失败：' + (j.error || ''));}"
"async function cccode(){let q='code=' + encodeURIComponent($('ccd').value) + '&bits=' + $('cbt').value + '&bit_us=' + $('cbu').value + '&repeat=' + $('crp').value;"
"let j=await (await fetch('/api/cc1101/remote/tx?' + q)).json();$('crc').textContent=j.ok?'已按编码发送':('发送失败：' + (j.error || ''));}"
"async function ccname(){let j=await (await fetch('/api/cc1101/config?name=' + encodeURIComponent($('cnm').value))).json();$('cout').textContent=j.ok?('名字已保存：' + j.chat_name):('保存失败：' + (j.error || ''));}"
"async function ccsend(){let t=$('cmsg').value;if(!t)return;let j=await (await fetch('/api/cc1101/chat/send?text=' + encodeURIComponent(t))).json();"
"$('cout').textContent=j.ok?('已排队发送，token ' + j.token + '，等对方 ACK…'):('发送失败：' + (j.error || ''));if(j.ok)$('cmsg').value='';}"
"async function ccchat(){let c=await (await fetch('/api/cc1101/chat')).json();if(!c.ok)return;"
"let ob=c.outbox;$('cout').textContent='发件状态：' + ob.state + (ob.token ? (' · token ' + ob.token + ' · 尝试 ' + ob.attempts + ' 次 · 「' + ob.text + '」') : '');"
"if(c.messages.length){$('cin').textContent=c.messages.map(m=>'[' + (m.from || '?') + '] ' + m.text + '  (' + m.rssi_dbm + ' dBm, ' + Math.round(m.age_ms/1000) + 's 前' + (m.legacy ? ', 裸帧' : '') + ')').join('\\n');}}"
"async function ccpoll(){try{let j=await (await fetch('/api/cc1101/status')).json();ccshow(j);if(j.mode==='chat')ccchat();"
"let rm=await (await fetch('/api/cc1101/remote/rx')).json();"
"if(rm.available&&rm.count!==window._rcc){window._rcc=rm.count;"
"$('crc').textContent=rm.decoded?('学到编码 #' + rm.count + '：' + rm.code_hex + '（' + rm.bits + ' 位，基准 ' + rm.bit_us + 'µs' + (rm.tristate ? '，三态 ' + rm.tristate : '') + '）'):('捕获到一帧原始波形 #' + rm.count + '（' + rm.edges + ' 段，未能解码，可直接重放）');"
"if(rm.decoded){$('ccd').value=rm.code_hex;$('cbt').value=rm.bits;$('cbu').value=rm.bit_us;}"
"$('ctm').textContent='原始时序 µs：' + rm.timings_us.join(',');}"
"let r=await (await fetch('/api/cc1101/rx')).json();"
"if(r.available){$('crx').textContent='接收 #' + r.count + ' · ' + r.len + 'B · RSSI ' + r.rssi_dbm + ' dBm · LQI ' + r.lqi + ' · CRC ' + (r.crc_ok ? 'OK' : 'BAD') + ' · ' + r.age_ms + 'ms 前\\nHEX: ' + r.hex + '\\nTXT: ' + r.text;}}catch(e){}}"
"ccpoll();setInterval(ccpoll,1500);"
"poll();setInterval(poll,2000);</script></body></html>";

static esp_err_t h_root(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_wifi_get(httpd_req_t *req)
{
    char *opts = malloc(4096);
    char *page = malloc(6144);
    if (!opts || !page) { free(opts); free(page); return ESP_ERR_NO_MEM; }
    opts[0] = 0;
    wifi_scan_config_t sc = {0};
    if (esp_wifi_scan_start(&sc, true) == ESP_OK) {
        uint16_t n = 16;
        wifi_ap_record_t rec[16];
        if (esp_wifi_scan_get_ap_records(&n, rec) == ESP_OK) {
            size_t off = 0;
            for (int i = 0; i < n; i++) {
                off += snprintf(opts + off, 4096 - off, "<option>%s</option>", (char *)rec[i].ssid);
                if (off >= 4000) break;
            }
        }
    }
    snprintf(page, 6144,
        "<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>WiFi 设置</title>"
        "<style>body{font-family:system-ui,sans-serif;max-width:420px;margin:24px auto;padding:0 16px}"
        "input{width:100%%;padding:10px;margin:6px 0 14px;box-sizing:border-box}"
        "button{padding:10px 20px;font-size:16px}</style></head><body>"
        "<h2>WiFi 设置</h2><form method=\"POST\" action=\"/wifi\">"
        "<label>WiFi 名称 (可从列表选或手填)</label>"
        "<input name=\"ssid\" list=\"nets\" value=\"%s\"><datalist id=\"nets\">%s</datalist>"
        "<label>密码</label><input name=\"pass\" type=\"password\">"
        "<button>保存并重启</button></form>"
        "<p>当前模式: %s</p><p><a href=\"/\">返回控制页</a></p></body></html>",
        s_ssid, opts, s_ap_mode ? "配网热点 AP" : "已连接 STA");
    httpd_resp_set_type(req, "text/html");
    esp_err_t e = httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
    free(opts); free(page);
    return e;
}

static esp_err_t save_wifi_and_reboot(httpd_req_t *req, const char *body, bool json_reply)
{
    char ssid[33] = "", pass[65] = "";
    if (!get_str_param(req, body, "ssid", ssid, sizeof(ssid)) || ssid[0] == 0) {
        if (json_reply) return send_json(req, "{\"ok\":false,\"error\":\"need ssid\"}");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID empty");
        return ESP_OK;
    }
    get_str_param(req, body, "pass", pass, sizeof(pass));
    nvs_set_str(s_nvs, "ssid", ssid);
    nvs_set_str(s_nvs, "pass", pass);
    nvs_commit(s_nvs);
    if (json_reply) send_json(req, "{\"ok\":true,\"msg\":\"saved, rebooting\"}");
    else {
        httpd_resp_set_type(req, "text/html");
        httpd_resp_send(req, "<meta charset=utf-8>已保存, 正在重启…", HTTPD_RESP_USE_STRLEN);
    }
    xTaskCreate(restart_later, "reboot", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t h_wifi_post(httpd_req_t *req)
{
    char *body = read_body(req);
    esp_err_t e = save_wifi_and_reboot(req, body, false);
    free(body);
    return e;
}

/* ================= API ================= */
static esp_err_t h_status(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char buf[768];
    status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_set(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float a;
    bool ok = get_num_param(req, body, "angle", &a);
    free(body);
    if (!ok) return send_json(req, "{\"ok\":false,\"error\":\"need angle\"}");
    set_angle(a, true);
    char buf[768]; status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_relative(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float d;
    bool ok = get_num_param(req, body, "delta", &d);
    free(body);
    if (!ok) return send_json(req, "{\"ok\":false,\"error\":\"need delta\"}");
    set_angle(base_angle() + d, true);
    char buf[768]; status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_pulse(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);

    float cancel = 0;
    if (get_num_param(req, body, "cancel", &cancel) && cancel > 0) {
        free(body);
        if (s_pulse_active) {
            s_tgt = s_pulse_return;
            s_pulse_stage = PULSE_RETURNING;
        }
        char buf[768]; status_json(buf, sizeof(buf));
        return send_json(req, buf);
    }

    float hold_f;
    uint32_t hold_ms = 1000;
    if (get_num_param(req, body, "hold_ms", &hold_f)) {
        hold_ms = hold_f < 0 ? 0 : (uint32_t)(hold_f + 0.5f);
    } else if (get_num_param(req, body, "hold_s", &hold_f) ||
               get_num_param(req, body, "hold_seconds", &hold_f) ||
               get_num_param(req, body, "dwell_s", &hold_f) ||
               get_num_param(req, body, "stay_s", &hold_f)) {
        hold_ms = hold_f < 0 ? 0 : (uint32_t)(hold_f * 1000.0f + 0.5f);
    } else if (get_num_param(req, body, "dwell_ms", &hold_f) ||
               get_num_param(req, body, "stay_ms", &hold_f)) {
        hold_ms = hold_f < 0 ? 0 : (uint32_t)(hold_f + 0.5f);
    }
    if (hold_ms > 3600000) {
        free(body);
        return send_json(req, "{\"ok\":false,\"error\":\"hold_ms must be 0..3600000\"}");
    }

    float base = base_angle();
    float delta = 0, angle = 0;
    bool has_delta = get_num_param(req, body, "delta", &delta);
    bool has_angle = get_num_param(req, body, "angle", &angle);
    if (has_delta == has_angle) {
        free(body);
        return send_json(req, "{\"ok\":false,\"error\":\"give exactly one of angle or delta\"}");
    }
    float target = has_delta ? base + delta : angle;

    float return_angle = base;
    bool has_return = get_num_param(req, body, "return_angle", &return_angle) ||
                      get_num_param(req, body, "restore_angle", &return_angle);
    free(body);

    start_pulse(target, return_angle, hold_ms, has_return);
    char buf[768]; status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_sweep(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float on = 0;
    get_num_param(req, body, "on", &on);
    free(body);
    if (on > 0) cancel_pulse();
    s_sweep = on > 0;
    char buf[768]; status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_calibrate(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float v;
    if (get_num_param(req, body, "min_us", &v)) { s_min_us = (int)v; nvs_set_i32(s_nvs, "min_us", s_min_us); }
    if (get_num_param(req, body, "max_us", &v)) { s_max_us = (int)v; nvs_set_i32(s_nvs, "max_us", s_max_us); }
    free(body);
    nvs_commit(s_nvs);
    servo_write(s_cur);
    char buf[768]; status_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_api_wifi(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    esp_err_t e = save_wifi_and_reboot(req, body, true);
    free(body);
    return e;
}

static esp_err_t h_reboot(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    send_json(req, "{\"ok\":true}");
    xTaskCreate(restart_later, "reboot", 2048, NULL, 5, NULL);
    return ESP_OK;
}

static esp_err_t h_catchall(httpd_req_t *req)
{
    if (s_ap_mode) {  /* captive portal: 未知地址跳配网页 */
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/wifi");
        return httpd_resp_send(req, NULL, 0);
    }
    ESP_LOGW(TAG, "404: method=%d uri=%s", req->method, req->uri);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "{\"ok\":false,\"error\":\"not found\"}");
}


/* ================= CC1101 接口 ================= */
static const char *chat_state_name(int s)
{
    switch (s) {
        case CC_CHAT_QUEUED:  return "queued";
        case CC_CHAT_SENDING: return "sending";
        case CC_CHAT_ACKED:   return "acked";
        case CC_CHAT_FAILED:  return "failed";
        default:              return "idle";
    }
}

static void cc_info_json(char *buf, size_t len)
{
    cc1101_info_t i;
    cc1101_get_info(&i);
    char name[CC1101_CHAT_NAME_MAX + 1];
    cc1101_chat_get_name(name, sizeof(name));
    cc1101_chat_outbox_t ob;
    cc1101_chat_outbox(&ob);
    snprintf(buf, len,
        "{\"ok\":true,\"present\":%s,\"partnum\":%u,\"version\":%u,"
        "\"freq_mhz\":%.2f,\"power_dbm\":%d,\"modulation\":%d,\"modulation_name\":\"%s\","
        "\"rssi_dbm\":%d,\"marcstate\":%u,\"rx_on\":%s,\"rx_count\":%lu,"
        "\"mode\":\"%s\",\"remote_count\":%lu,"
        "\"chat_name\":\"%s\",\"chat_rx_count\":%lu,\"chat_out_state\":\"%s\",\"chat_out_token\":%lu}",
        i.present ? "true" : "false", i.partnum, i.version,
        i.freq_mhz, i.power_dbm, i.modulation, cc1101_mod_name(i.modulation),
        i.rssi_dbm, i.marcstate, i.rx_on ? "true" : "false",
        (unsigned long)cc1101_rx_count(),
        i.rf_mode == CC_MODE_REMOTE ? "remote" : (i.rf_mode == CC_MODE_CHAT ? "chat" : "packet"),
        (unsigned long)i.remote_count,
        name, (unsigned long)cc1101_chat_rx_count(), chat_state_name(ob.state),
        (unsigned long)ob.token);
}

static esp_err_t h_cc_status(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char buf[768];
    cc_info_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static esp_err_t h_cc_regs(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    uint8_t regs[0x2F], st[4];
    if (cc1101_dump_regs(regs, st) != 0)
        return send_json(req, "{\"ok\":false,\"error\":\"cc1101 absent\"}");
    char *buf = malloc(2048);
    if (!buf) return ESP_ERR_NO_MEM;
    int off = snprintf(buf, 2048, "{\"ok\":true,\"regs\":{");
    for (int i = 0; i <= 0x2E; i++)
        off += snprintf(buf + off, 2048 - off, "%s\"0x%02X\":%u", i ? "," : "", i, regs[i]);
    off += snprintf(buf + off, 2048 - off,
        "},\"marcstate\":%u,\"rssi_raw\":%u,\"rxbytes\":%u,\"pktstatus\":%u}",
        st[0], st[1], st[2], st[3]);
    esp_err_t e = send_json(req, buf);
    free(buf);
    return e;
}

static esp_err_t h_cc_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float f;
    const char *err = NULL;
    if (get_num_param(req, body, "freq_mhz", &f)) {
        if (cc1101_set_freq(f) != ESP_OK) err = "bad freq_mhz (300-348/387-464/779-928) or module absent";
    }
    char modname[16];
    if (!err && get_str_param(req, body, "modulation", modname, sizeof(modname))) {
        int m = -1;
        if (!strcasecmp(modname, "gfsk")) m = 1;
        else if (!strcasecmp(modname, "2fsk") || !strcasecmp(modname, "2-fsk")) m = 0;
        else if (!strcasecmp(modname, "ask") || !strcasecmp(modname, "ook") || !strcasecmp(modname, "ask/ook")) m = 2;
        else if (!strcasecmp(modname, "4fsk") || !strcasecmp(modname, "4-fsk")) m = 3;
        else if (!strcasecmp(modname, "msk")) m = 4;
        if (m < 0 || cc1101_set_modulation(m) != ESP_OK) err = "bad modulation name";
    } else if (!err && get_num_param(req, body, "mod", &f)) {
        if (cc1101_set_modulation((int)f) != ESP_OK) err = "bad mod (0..4) or module absent";
    }
    if (!err && get_num_param(req, body, "power_dbm", &f)) {
        if (cc1101_set_power((int)f) != ESP_OK) err = "bad power_dbm (-30..12) or module absent";
    }
    char modebuf[12];
    if (!err && get_str_param(req, body, "mode", modebuf, sizeof(modebuf))) {
        int m = !strcasecmp(modebuf, "remote") ? CC_MODE_REMOTE
              : !strcasecmp(modebuf, "chat") ? CC_MODE_CHAT
              : !strcasecmp(modebuf, "packet") ? CC_MODE_PACKET : -1;
        if (m < 0 || cc1101_set_mode(m) != ESP_OK) err = "bad mode (packet/remote/chat) or module absent";
    }
    char namebuf[CC1101_CHAT_NAME_MAX + 1];
    if (!err && get_str_param(req, body, "name", namebuf, sizeof(namebuf))) {
        if (cc1101_chat_set_name(namebuf) != ESP_OK) err = "bad name (1-10 printable ASCII)";
    }
    if (!err && get_num_param(req, body, "rx", &f)) cc1101_set_rx(f > 0);
    free(body);
    char buf[768];
    if (err) {
        snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\"}", err);
        return send_json(req, buf);
    }
    cc_info_json(buf, sizeof(buf));
    return send_json(req, buf);
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int hex_parse(const char *s, uint8_t *out, int max)
{
    int n = 0;
    while (*s) {
        while (*s == ' ' || *s == ',' || *s == ':' || *s == '-') s++;
        if (!*s) break;
        int hi = hex_val(s[0]), lo = s[1] ? hex_val(s[1]) : -1;
        if (hi < 0 || lo < 0 || n >= max) return -1;
        out[n++] = (uint8_t)((hi << 4) | lo);
        s += 2;
    }
    return n;
}

static esp_err_t h_cc_tx(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    uint8_t data[CC1101_MAX_PAYLOAD];
    int n = -1;
    char sbuf[200];
    char resp[256];
    if (get_str_param(req, body, "hex", sbuf, sizeof(sbuf))) {
        n = hex_parse(sbuf, data, sizeof(data));
        if (n < 0) {
            free(body);
            return send_json(req, "{\"ok\":false,\"error\":\"bad hex\"}");
        }
    } else if (get_str_param(req, body, "text", sbuf, sizeof(sbuf))) {
        n = (int)strlen(sbuf);
        if (n > (int)sizeof(data)) n = sizeof(data);
        memcpy(data, sbuf, n);
    }
    free(body);
    if (n <= 0) return send_json(req, "{\"ok\":false,\"error\":\"need text or hex, 1..61 bytes\"}");
    if (cc1101_send(data, (uint8_t)n) != ESP_OK)
        return send_json(req, "{\"ok\":false,\"error\":\"send failed (module absent?)\"}");
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"sent\":%d}", n);
    return send_json(req, resp);
}

static esp_err_t h_cc_rx(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    float f;
    bool clear = get_num_param(req, NULL, "clear", &f) && f > 0;
    cc1101_packet_t pkt;
    char buf[1024];
    if (!cc1101_last_packet(&pkt, clear)) {
        snprintf(buf, sizeof(buf), "{\"ok\":true,\"available\":false,\"rx_count\":%lu}",
                 (unsigned long)cc1101_rx_count());
        return send_json(req, buf);
    }
    char hex[CC1101_MAX_PAYLOAD * 3 + 1];
    char txt[CC1101_MAX_PAYLOAD + 1];
    size_t off = 0;
    for (int i = 0; i < pkt.len; i++) {
        off += snprintf(hex + off, sizeof(hex) - off, "%02X", pkt.data[i]);
        txt[i] = (pkt.data[i] >= 32 && pkt.data[i] < 127 && pkt.data[i] != '"' && pkt.data[i] != '\\')
                 ? (char)pkt.data[i] : '.';
    }
    hex[off] = 0;
    txt[pkt.len] = 0;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    snprintf(buf, sizeof(buf),
        "{\"ok\":true,\"available\":true,\"count\":%lu,\"len\":%u,\"hex\":\"%s\",\"text\":\"%s\","
        "\"rssi_dbm\":%d,\"lqi\":%u,\"crc_ok\":%s,\"age_ms\":%lu}",
        (unsigned long)pkt.count, pkt.len, hex, txt,
        pkt.rssi_dbm, pkt.lqi, pkt.crc_ok ? "true" : "false",
        (unsigned long)(now - pkt.ts_ms));
    return send_json(req, buf);
}


/* ---- 遥控模式接口 ---- */
static esp_err_t h_cc_remote_rx(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    float f;
    bool clear = get_num_param(req, NULL, "clear", &f) && f > 0;
    cc1101_capture_t *cap = malloc(sizeof(cc1101_capture_t));
    if (!cap) return ESP_ERR_NO_MEM;
    if (!cc1101_remote_capture(cap, clear)) {
        free(cap);
        return send_json(req, "{\"ok\":true,\"available\":false}");
    }
    size_t caplen = 1024 + (size_t)cap->edges * 7;
    char *buf = malloc(caplen);
    if (!buf) { free(cap); return ESP_ERR_NO_MEM; }
    size_t off = snprintf(buf, caplen,
        "{\"ok\":true,\"available\":true,\"count\":%lu,\"edges\":%u,\"age_ms\":%lu,"
        "\"decoded\":%s,\"code\":%lu,\"code_hex\":\"0x%lX\",\"bits\":%d,\"bit_us\":%d,"
        "\"tristate\":\"%s\",\"timings_us\":[",
        (unsigned long)cap->count, cap->edges,
        (unsigned long)((uint32_t)(esp_timer_get_time() / 1000) - cap->ts_ms),
        cap->decoded ? "true" : "false",
        (unsigned long)cap->code, (unsigned long)cap->code, cap->bits, cap->bit_us,
        cap->tristate);
    for (int i = 0; i < cap->edges && off < caplen - 16; i++)
        off += snprintf(buf + off, caplen - off, "%s%u", i ? "," : "", cap->dur_us[i]);
    snprintf(buf + off, caplen - off, "]}");
    free(cap);
    esp_err_t e = send_json(req, buf);
    free(buf);
    return e;
}

static esp_err_t h_cc_remote_tx(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float f;
    int repeat = 4;
    if (get_num_param(req, body, "repeat", &f)) repeat = (int)f;
    esp_err_t err = ESP_ERR_INVALID_ARG;
    char codebuf[20];
    char *tbuf = malloc(8192);
    bool has_timings = tbuf && get_str_param(req, body, "timings", tbuf, 8192);
    if (get_num_param(req, body, "replay", &f) && f > 0) {
        cc1101_capture_t *cap = malloc(sizeof(cc1101_capture_t));
        if (!cap) { free(tbuf); free(body); return ESP_ERR_NO_MEM; }
        if (!cc1101_remote_capture(cap, false)) {
            free(cap); free(tbuf); free(body);
            return send_json(req, "{\"ok\":false,\"error\":\"no capture to replay\"}");
        }
        if (!get_num_param(req, body, "repeat", &f)) repeat = 1; /* 捕获本身已含遥控连发的重复帧 */
        err = cc1101_remote_send_timings(cap->dur_us, cap->edges, repeat);
        free(cap);
    } else if (has_timings) {
        static uint16_t d[CC1101_CAP_MAX];
        int n = 0;
        char *save = NULL;
        for (char *tok = strtok_r(tbuf, ", ", &save); tok && n < CC1101_CAP_MAX;
             tok = strtok_r(NULL, ", ", &save)) {
            long v = strtol(tok, NULL, 10);
            if (v <= 0 || v > 65535) { n = -1; break; }
            d[n++] = (uint16_t)v;
        }
        if (n >= 2) err = cc1101_remote_send_timings(d, n, repeat);
    } else if (get_str_param(req, body, "code", codebuf, sizeof(codebuf))) {
        int bits = 24, bit_us = 350;
        if (get_num_param(req, body, "bits", &f)) bits = (int)f;
        if (get_num_param(req, body, "bit_us", &f)) bit_us = (int)f;
        uint32_t code = (uint32_t)strtoul(codebuf, NULL, 0);
        err = cc1101_remote_send_code(code, bits, bit_us, repeat);
    } else {
        free(tbuf);
        free(body);
        return send_json(req, "{\"ok\":false,\"error\":\"need replay=1, code, or timings\"}");
    }
    free(tbuf);
    free(body);
    if (err != ESP_OK) return send_json(req, "{\"ok\":false,\"error\":\"remote send failed (module absent or bad args)\"}");
    return send_json(req, "{\"ok\":true}");
}

/* 聊天模式: 发一条消息给 Cap-CC1101-SubG-Chat (异步, 后台等 ACK 重试) */
static esp_err_t h_cc_chat_send(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    char text[CC1101_CHAT_MAX_TEXT + 1];
    bool has = get_str_param(req, body, "text", text, sizeof(text));
    free(body);
    if (!has) return send_json(req, "{\"ok\":false,\"error\":\"need text\"}");
    esp_err_t err = cc1101_chat_send(text);
    if (err == ESP_ERR_INVALID_ARG)
        return send_json(req, "{\"ok\":false,\"error\":\"text must be 1..56 printable ASCII (incl. name block)\"}");
    if (err != ESP_OK)
        return send_json(req, "{\"ok\":false,\"error\":\"not in chat mode, module absent, or previous message still sending\"}");
    cc1101_chat_outbox_t ob;
    cc1101_chat_outbox(&ob);
    char buf[192];
    snprintf(buf, sizeof(buf), "{\"ok\":true,\"token\":%lu,\"state\":\"%s\"}",
             (unsigned long)ob.token, chat_state_name(ob.state));
    return send_json(req, buf);
}

static int json_escape_into(char *dst, size_t cap, int pos, const char *src)
{
    while (*src && pos < (int)cap - 8) {
        unsigned char c = (unsigned char)*src++;
        if (c == '"' || c == '\\') { dst[pos++] = '\\'; dst[pos++] = (char)c; }
        else if (c >= 0x20 && c < 0x7F) dst[pos++] = (char)c;
        else pos += snprintf(dst + pos, cap - pos, "\\u%04x", c);
    }
    if (pos < (int)cap) dst[pos] = 0;
    return pos;
}

/* 聊天模式: 收件箱 + 发件状态; ?clear=1 清空收件箱 */
static esp_err_t h_cc_chat(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float f;
    if (get_num_param(req, body, "clear", &f) && f > 0) cc1101_chat_inbox_clear();
    free(body);
    char *buf = malloc(4096);
    if (!buf) return ESP_ERR_NO_MEM;
    char name[CC1101_CHAT_NAME_MAX + 1];
    cc1101_chat_get_name(name, sizeof(name));
    cc1101_chat_outbox_t ob;
    cc1101_chat_outbox(&ob);
    uint32_t tx_frames;
    int tx_err;
    uint8_t tx_marc;
    cc1101_chat_tx_stats(&tx_frames, &tx_err, &tx_marc);
    int pos = snprintf(buf, 4096,
        "{\"ok\":true,\"name\":\"%s\",\"rx_count\":%lu,"
        "\"tx_frames\":%lu,\"last_tx_err\":%d,\"last_tx_marc\":%u,"
        "\"outbox\":{\"state\":\"%s\",\"token\":%lu,\"attempts\":%d,\"text\":\"",
        name, (unsigned long)cc1101_chat_rx_count(),
        (unsigned long)tx_frames, tx_err, tx_marc,
        chat_state_name(ob.state), (unsigned long)ob.token, ob.attempts);
    pos = json_escape_into(buf, 4096, pos, ob.text);
    pos += snprintf(buf + pos, 4096 - pos, "\"},\"messages\":[");
    static cc1101_chat_msg_t msgs[CC1101_CHAT_INBOX];
    int n = cc1101_chat_inbox(msgs, CC1101_CHAT_INBOX);
    for (int k = 0; k < n; k++) {
        pos += snprintf(buf + pos, 4096 - pos, "%s{\"from\":\"", k ? "," : "");
        pos = json_escape_into(buf, 4096, pos, msgs[k].from);
        pos += snprintf(buf + pos, 4096 - pos, "\",\"text\":\"");
        pos = json_escape_into(buf, 4096, pos, msgs[k].text);
        pos += snprintf(buf + pos, 4096 - pos,
            "\",\"rssi_dbm\":%d,\"lqi\":%d,\"token\":%lu,\"age_ms\":%lu,\"legacy\":%s}",
            msgs[k].rssi_dbm, msgs[k].lqi, (unsigned long)msgs[k].token,
            (unsigned long)msgs[k].age_ms, msgs[k].legacy ? "true" : "false");
    }
    pos += snprintf(buf + pos, 4096 - pos, "]}");
    esp_err_t err = send_json(req, buf);
    free(buf);
    return err;
}

static int s_handlers_ok = 0;
static void reg_uri(httpd_handle_t srv, const char *uri, httpd_method_t method,
                    esp_err_t (*handler)(httpd_req_t *))
{
    httpd_uri_t u = { .uri = uri, .method = method, .handler = handler };
    esp_err_t e = httpd_register_uri_handler(srv, &u);
    if (e != ESP_OK) {
        /* 注册失败必须喊出来: 曾因默认 max_uri_handlers=8 静默溢出, /api/pulse 等全 404 */
        ESP_LOGE(TAG, "register %s failed: %s", uri, esp_err_to_name(e));
    } else {
        s_handlers_ok++;
    }
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 32;   /* 默认只有 8, 本固件有 28 个, 不改必溢出 */
    cfg.max_open_sockets = 13;   /* 默认 7: 配网时手机探测+页面轮询会打满, accept 报 ENFILE(23) */
    cfg.lru_purge_enable = true; /* 满了淘汰最久未用的连接, 而不是拒绝新连接 */
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed");
        return;
    }
    reg_uri(srv, "/", HTTP_GET, h_root);
    reg_uri(srv, "/wifi", HTTP_GET, h_wifi_get);
    reg_uri(srv, "/wifi", HTTP_POST, h_wifi_post);
    reg_uri(srv, "/api/status", HTTP_GET, h_status);
    reg_uri(srv, "/api/set", HTTP_GET, h_set);
    reg_uri(srv, "/api/set", HTTP_POST, h_set);
    reg_uri(srv, "/api/relative", HTTP_GET, h_relative);
    reg_uri(srv, "/api/relative", HTTP_POST, h_relative);
    reg_uri(srv, "/api/pulse", HTTP_GET, h_pulse);
    reg_uri(srv, "/api/pulse", HTTP_POST, h_pulse);
    reg_uri(srv, "/api/sweep", HTTP_GET, h_sweep);
    reg_uri(srv, "/api/sweep", HTTP_POST, h_sweep);
    reg_uri(srv, "/api/calibrate", HTTP_POST, h_calibrate);
    reg_uri(srv, "/api/wifi", HTTP_POST, h_api_wifi);
    reg_uri(srv, "/api/reboot", HTTP_POST, h_reboot);
    reg_uri(srv, "/api/cc1101/status", HTTP_GET, h_cc_status);
    reg_uri(srv, "/api/cc1101/regs", HTTP_GET, h_cc_regs);
    reg_uri(srv, "/api/cc1101/config", HTTP_GET, h_cc_config);
    reg_uri(srv, "/api/cc1101/config", HTTP_POST, h_cc_config);
    reg_uri(srv, "/api/cc1101/tx", HTTP_GET, h_cc_tx);
    reg_uri(srv, "/api/cc1101/tx", HTTP_POST, h_cc_tx);
    reg_uri(srv, "/api/cc1101/rx", HTTP_GET, h_cc_rx);
    reg_uri(srv, "/api/cc1101/remote/rx", HTTP_GET, h_cc_remote_rx);
    reg_uri(srv, "/api/cc1101/remote/tx", HTTP_GET, h_cc_remote_tx);
    reg_uri(srv, "/api/cc1101/remote/tx", HTTP_POST, h_cc_remote_tx);
    reg_uri(srv, "/api/cc1101/chat", HTTP_GET, h_cc_chat);
    reg_uri(srv, "/api/cc1101/chat/send", HTTP_GET, h_cc_chat_send);
    reg_uri(srv, "/api/cc1101/chat/send", HTTP_POST, h_cc_chat_send);
    reg_uri(srv, "/*", HTTP_GET, h_catchall);
    ESP_LOGI(TAG, "HTTP server started, %d uri handlers registered", s_handlers_ok);
}

/* ================= WiFi ================= */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry < 8) {
            s_retry++;
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_wifi_eg, WIFI_FAIL_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "STA IP: " IPSTR, IP2STR(&e->ip_info.ip));
        s_retry = 0;
        xEventGroupSetBits(s_wifi_eg, WIFI_CONNECTED_BIT);
    }
}

static void start_ap(void)
{
    s_ap_mode = true;
    esp_wifi_stop();
    wifi_config_t cfg = {0};
    memcpy(cfg.ap.ssid, AP_SSID, strlen(AP_SSID));
    cfg.ap.ssid_len = strlen(AP_SSID);
    cfg.ap.max_connection = 4;
    cfg.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    dns_server_config_t dcfg = DNS_SERVER_CONFIG_SINGLE("*", "WIFI_AP_DEF");
    start_dns_server(&dcfg);
    ESP_LOGW(TAG, "AP mode: connect to %s, open http://192.168.4.1", AP_SSID);
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(nvs_open("sg90", NVS_READWRITE, &s_nvs));
    ESP_LOGI(TAG, "firmware version " FW_VERSION);

    size_t n = sizeof(s_ssid);
    nvs_get_str(s_nvs, "ssid", s_ssid, &n);
    n = sizeof(s_pass);
    nvs_get_str(s_nvs, "pass", s_pass, &n);
    int32_t v;
    if (nvs_get_i32(s_nvs, "min_us", &v) == ESP_OK) s_min_us = v;
    if (nvs_get_i32(s_nvs, "max_us", &v) == ESP_OK) s_max_us = v;
    /* 初始角按要求固定 0 度: 不读 NVS 里的上次 angle, 并覆盖它防旧值残留 */
    s_cur = s_tgt = BOOT_ANGLE;
    nvs_set_i32(s_nvs, "angle", BOOT_ANGLE);
    nvs_commit(s_nvs);
    ESP_LOGI(TAG, "servo boot angle fixed at %d deg", BOOT_ANGLE);

    servo_init();
    xTaskCreate(servo_task, "servo", 3072, NULL, 5, NULL);
    cc1101_init();   /* 检测不到 CC1101 模块也不影响舵机/WiFi */

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    s_wifi_eg = xEventGroupCreate();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    bool connected = false;
    if (s_ssid[0] != 0) {
        wifi_config_t cfg = {0};
        strlcpy((char *)cfg.sta.ssid, s_ssid, sizeof(cfg.sta.ssid));
        strlcpy((char *)cfg.sta.password, s_pass, sizeof(cfg.sta.password));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
        ESP_ERROR_CHECK(esp_wifi_start());
        EventBits_t bits = xEventGroupWaitBits(s_wifi_eg, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                               pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));
        connected = (bits & WIFI_CONNECTED_BIT) != 0;
        if (!connected) ESP_LOGW(TAG, "STA connect failed, fallback to AP");
    }
    if (connected) {
        ESP_ERROR_CHECK(mdns_init());
        ESP_ERROR_CHECK(mdns_hostname_set(MDNS_NAME));
        ESP_ERROR_CHECK(mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0));
        ESP_LOGI(TAG, "mDNS: http://%s.local", MDNS_NAME);
    } else {
        start_ap();
    }
    start_http();
}
