/*
 * ESP32-C3 (合宙 CORE-ESP32C3) + CC1101 —— SubG-Chat 网页聊天版 (ESP-IDF)
 * 只做一件事: 与 CardputerZero 的 Cap-CC1101-SubG-Chat 应用互发消息, 网页控制.
 * 由 sg90/idf 剥离: 去掉 SG90 舵机、CC1101 数据包模式与遥控学码模式.
 *
 * 功能: 热点配网 (captive portal + DNS) / Web 聊天页 / REST JSON API /
 *       NVS 存凭据与射频设置 / mDNS subg-chat.local
 *
 * 接线: CC1101 SCK=GPIO5, MOSI=GPIO6, MISO=GPIO7, CSN=GPIO10, GDO0=GPIO3, VCC=3.3V.
 * 烧录: idf.py set-target esp32c3 && idf.py -p <PORT> flash monitor
 */
#include <string.h>
#include <stdlib.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "cJSON.h"
#include "mdns.h"
#include "dns_server.h"
#include "cc1101.h"

static const char *TAG = "subgchat";
#define FW_VERSION "1.1.0"

/* ---------------- 可改配置 ---------------- */
#define BOOT_GPIO       9
#define AP_SSID         "SubG-Chat-Setup"
#define MDNS_NAME       "subg-chat"
#define API_TOKEN       ""        /* 非空则 API 需 ?key=xxx 或 X-API-Key 头 */
/* ------------------------------------------ */

static nvs_handle_t s_nvs;
static char s_ssid[33] = "", s_pass[65] = "";
static volatile bool s_ap_mode = false;
static esp_netif_t *s_sta_netif = NULL, *s_ap_netif = NULL;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
static EventGroupHandle_t s_wifi_eg;
static int s_retry = 0;

/* BOOT 长按 3 秒清 WiFi 凭据重启进配网 (开机之后再长按; 上电瞬间按住会进下载模式) */
static void button_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BOOT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
    int64_t press_since = -1;
    while (1) {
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
        vTaskDelay(pdMS_TO_TICKS(50));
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

/* ================= 页面 ================= */
static const char INDEX_HTML[] =
"<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>SubG-Chat 聊天</title><style>"
"body{font-family:system-ui,sans-serif;max-width:520px;margin:24px auto;padding:0 16px}"
".row{display:flex;gap:8px;flex-wrap:wrap;justify-content:center;margin:10px 0}"
"button{padding:10px 16px;font-size:16px;border:1px solid #888;border-radius:8px;background:#f4f4f4}"
".panel{border:1px solid #ccc;border-radius:10px;padding:14px;margin:18px 0}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}"
"label{font-size:14px;color:#444} input,select{width:100%;padding:9px;margin-top:4px;box-sizing:border-box;font-size:16px}"
".wide{grid-column:1/-1} a{color:#06c} small{color:#666}"
"pre{text-align:left;white-space:pre-wrap;word-break:break-all;background:#f7f7f7;padding:8px;border-radius:6px;min-height:60px}"
"</style></head><body>"
"<h2>SubG-Chat · CC1101 聊天</h2>"
"<p><small id=\"cci\">检测中…</small></p>"
"<div class=\"panel\"><h3>消息</h3>"
"<div class=\"grid\">"
"<label class=\"wide\">消息（英文/数字，正文+名字块 ≤56 字节）<input id=\"cmsg\" type=\"text\" maxlength=\"56\"></label>"
"<button class=\"wide\" onclick=\"ccsend()\">发送消息</button>"
"</div><p><small id=\"cout\">发件状态：—</small></p>"
"<pre id=\"cin\">收件箱：（暂无）</pre>"
"<div class=\"row\"><button onclick=\"ccclear()\">清空收件箱</button></div>"
"<p><small>与 CardputerZero 的 Cap-CC1101-SubG-Chat 应用互通：两边频率须选同一预设（433 模块用 433.92 MHz）。"
"发送后等对方 ACK，最多重试 5 次；acked=对方已确认，failed=5 次无应答。</small></p></div>"
"<div class=\"panel\"><h3>射频与名字</h3>"
"<div class=\"grid\">"
"<label>频率预设（MHz）<select id=\"cf\">"
"<option value=\"315\">315.000</option><option value=\"433.92\" selected>433.920</option>"
"<option value=\"868\">868.000</option><option value=\"915\">915.000</option></select></label>"
"<label>发射功率（dBm）<select id=\"cp\">"
"<option>-30</option><option>-20</option><option>-15</option><option>-10</option>"
"<option>0</option><option>5</option><option>7</option><option selected>10</option></select></label>"
"<label>本机名字（1–10 可打印 ASCII）<input id=\"cnm\" type=\"text\" value=\"ESP32C3\" maxlength=\"10\"></label>"
"<button onclick=\"ccfg()\">应用并保存</button>"
"</div><p><small id=\"cfgst\">配置存 NVS，重启保留。模块匹配网络按 433 调校，跨频段收发距离会大幅缩水。</small></p></div>"
"<p><small id=\"st\">连接中…</small></p><p><a href=\"/wifi\">WiFi 设置</a></p>"
"<script>const $=id=>document.getElementById(id);"
"function ccshow(j){if(!j.present){$('cci').textContent='未检测到 CC1101 模块（检查接线/3.3V 供电）';return;}"
"$('cci').textContent='已连接 · ' + j.freq_mhz.toFixed(2) + ' MHz · 2-FSK 2.4kbps · ' + j.power_dbm + ' dBm · RSSI ' + j.rssi_dbm + ' dBm · ' + (j.rx_on ? '监听中' : '已停听');"
"if(!window._ccl){window._ccl=1;$('cf').value=j.freq_mhz;$('cp').value=j.power_dbm;$('cnm').value=j.chat_name;}}"
"async function ccfg(){let q='freq_mhz=' + $('cf').value + '&power_dbm=' + $('cp').value + '&name=' + encodeURIComponent($('cnm').value);"
"let j=await (await fetch('/api/config?' + q)).json();"
"if(j.ok){$('cfgst').textContent='已保存：' + j.freq_mhz.toFixed(3) + ' MHz · ' + j.power_dbm + ' dBm · 名字 ' + j.chat_name;window._ccl=0;ccshow(j);}"
"else $('cfgst').textContent='保存失败：' + (j.error || '');}"
"async function ccsend(){let t=$('cmsg').value;if(!t)return;let j=await (await fetch('/api/chat/send?text=' + encodeURIComponent(t))).json();"
"$('cout').textContent=j.ok?('已排队发送，token ' + j.token + '，等对方 ACK…'):('发送失败：' + (j.error || ''));if(j.ok)$('cmsg').value='';}"
"async function ccclear(){await fetch('/api/chat?clear=1');$('cin').textContent='收件箱：（暂无）';}"
"$('cmsg').addEventListener('keydown',e=>{if(e.key==='Enter')ccsend();});"
"async function ccchat(){let c=await (await fetch('/api/chat')).json();if(!c.ok)return;"
"let ob=c.outbox;$('cout').textContent='发件状态：' + ob.state + (ob.token ? (' · token ' + ob.token + ' · 尝试 ' + ob.attempts + ' 次 · 「' + ob.text + '」') : '');"
"if(c.messages.length){$('cin').textContent=c.messages.map(m=>'[' + (m.from || '?') + '] ' + m.text + '  (' + m.rssi_dbm + ' dBm, ' + Math.round(m.age_ms/1000) + 's 前' + (m.legacy ? ', 裸帧' : '') + ')').join('\\n');}}"
"async function poll(){try{let j=await (await fetch('/api/status')).json();ccshow(j);"
"$('st').textContent='IP '+j.ip+' · WiFi RSSI '+j.rssi+' dBm · 模式 '+j.mode+' · v'+(j.fw||'?');"
"if(j.present)ccchat();}catch(e){$('st').textContent='离线';}}"
"poll();setInterval(poll,1500);</script></body></html>";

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
        "<p>当前模式: %s</p><p><a href=\"/\">返回聊天页</a></p></body></html>",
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

/* CC1101 + 聊天状态 JSON (config 接口也复用它作回复) */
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
        "\"freq_mhz\":%.2f,\"power_dbm\":%d,\"modulation\":\"2-FSK\",\"bit_rate_kbps\":2.4,"
        "\"rssi_dbm\":%d,\"marcstate\":%u,\"rx_on\":%s,"
        "\"chat_name\":\"%s\",\"chat_rx_count\":%lu,\"chat_out_state\":\"%s\",\"chat_out_token\":%lu}",
        i.present ? "true" : "false", i.partnum, i.version,
        i.freq_mhz, i.power_dbm, i.rssi_dbm, i.marcstate, i.rx_on ? "true" : "false",
        name, (unsigned long)cc1101_chat_rx_count(), chat_state_name(ob.state),
        (unsigned long)ob.token);
}

static esp_err_t h_status(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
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
    char *buf = malloc(768);
    if (!buf) return ESP_ERR_NO_MEM;
    cc1101_info_t ci;
    cc1101_get_info(&ci);
    char name[CC1101_CHAT_NAME_MAX + 1];
    cc1101_chat_get_name(name, sizeof(name));
    snprintf(buf, 768,
        "{\"ok\":true,\"fw\":\"" FW_VERSION "\",\"mode\":\"%s\",\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
        "\"present\":%s,\"freq_mhz\":%.2f,\"power_dbm\":%d,\"rssi_dbm\":%d,\"rx_on\":%s,\"chat_name\":\"%s\"}",
        s_ap_mode ? "AP" : "STA", s_ap_mode ? AP_SSID : s_ssid, ip, rssi,
        ci.present ? "true" : "false", ci.freq_mhz, ci.power_dbm, ci.rssi_dbm,
        ci.rx_on ? "true" : "false", name);
    esp_err_t e = send_json(req, buf);
    free(buf);
    return e;
}

/* GET/POST /api/config: freq_mhz / power_dbm / name / rx (均存 NVS, rx 除外) */
static esp_err_t h_config(httpd_req_t *req)
{
    if (!check_auth(req)) return ESP_OK;
    char *body = read_body(req);
    float f;
    const char *err = NULL;
    if (get_num_param(req, body, "freq_mhz", &f)) {
        if (cc1101_set_freq(f) != ESP_OK) err = "bad freq_mhz (300-348/387-464/779-928) or module absent";
    }
    if (!err && get_num_param(req, body, "power_dbm", &f)) {
        if (cc1101_set_power((int)f) != ESP_OK) err = "bad power_dbm (-30..12) or module absent";
    }
    char namebuf[CC1101_CHAT_NAME_MAX + 1];
    if (!err && get_str_param(req, body, "name", namebuf, sizeof(namebuf))) {
        if (cc1101_chat_set_name(namebuf) != ESP_OK) err = "bad name (1-10 printable ASCII)";
    }
    if (!err && get_num_param(req, body, "rx", &f)) cc1101_set_rx(f > 0);
    free(body);
    char buf[640];
    if (err) {
        snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\"}", err);
        return send_json(req, buf);
    }
    cc_info_json(buf, sizeof(buf));
    return send_json(req, buf);
}

/* GET/POST /api/chat/send?text=... 发一条消息 (异步排队, 后台等 ACK 重试) */
static esp_err_t h_chat_send(httpd_req_t *req)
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
        return send_json(req, "{\"ok\":false,\"error\":\"module absent or previous message still sending\"}");
    cc1101_chat_outbox_t ob;
    cc1101_chat_outbox(&ob);
    char buf[192];
    snprintf(buf, sizeof(buf), "{\"ok\":true,\"token\":%lu,\"state\":\"%s\"}",
             (unsigned long)ob.token, chat_state_name(ob.state));
    return send_json(req, buf);
}

/* GET /api/chat: 收件箱 (最近 16 条) + 发件状态; ?clear=1 清空收件箱 */
static esp_err_t h_chat(httpd_req_t *req)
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

/* GET /api/regs: 寄存器只读转储 (调试用) */
static esp_err_t h_regs(httpd_req_t *req)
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

static int s_handlers_ok = 0;
static void reg_uri(httpd_handle_t srv, const char *uri, httpd_method_t method,
                    esp_err_t (*handler)(httpd_req_t *))
{
    httpd_uri_t u = { .uri = uri, .method = method, .handler = handler };
    esp_err_t e = httpd_register_uri_handler(srv, &u);
    if (e != ESP_OK) {
        /* 注册失败必须喊出来: 默认 max_uri_handlers=8, 溢出会静默 404 (sg90 项目踩过) */
        ESP_LOGE(TAG, "register %s failed: %s", uri, esp_err_to_name(e));
    } else {
        s_handlers_ok++;
    }
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 24;   /* 本固件 15 个 handler, 默认 8 必溢出 */
    cfg.max_open_sockets = 13;   /* 配网时手机探测+页面轮询会打满默认 7 */
    cfg.lru_purge_enable = true;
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
    reg_uri(srv, "/api/config", HTTP_GET, h_config);
    reg_uri(srv, "/api/config", HTTP_POST, h_config);
    reg_uri(srv, "/api/chat", HTTP_GET, h_chat);
    reg_uri(srv, "/api/chat/send", HTTP_GET, h_chat_send);
    reg_uri(srv, "/api/chat/send", HTTP_POST, h_chat_send);
    reg_uri(srv, "/api/regs", HTTP_GET, h_regs);
    reg_uri(srv, "/api/wifi", HTTP_POST, h_api_wifi);
    reg_uri(srv, "/api/reboot", HTTP_POST, h_reboot);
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
    ESP_ERROR_CHECK(nvs_open("subgchat", NVS_READWRITE, &s_nvs));
    ESP_LOGI(TAG, "firmware version " FW_VERSION " (chat-only)");

    size_t n = sizeof(s_ssid);
    nvs_get_str(s_nvs, "ssid", s_ssid, &n);
    n = sizeof(s_pass);
    nvs_get_str(s_nvs, "pass", s_pass, &n);

    xTaskCreate(button_task, "button", 2048, NULL, 5, NULL);
    cc1101_init();   /* 检测不到 CC1101 模块不影响 WiFi/配网 */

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