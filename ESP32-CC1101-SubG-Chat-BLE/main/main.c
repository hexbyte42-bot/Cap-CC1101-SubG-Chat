/*
 * ESP32-C3 + CC1101 —— SubG-Chat BLE 桥接固件 (NimBLE, 无 WiFi)
 *
 * 用途: 手机/桌面浏览器里的 PWA 通过 Web Bluetooth 连本机 BLE GATT,
 *       经 CC1101 Sub-GHz 与 CardputerZero 的 Cap-CC1101-SubG-Chat 互发消息.
 *       复用 cc1101.c 的聊天引擎 (与 WiFi 版同一套协议/寄存器).
 *
 * GATT (Nordic UART Service 风格 UUID):
 *   service 6e400001-b5a3-f393-e0a9-e50e24dcca9e
 *   TX write   6e400002-...  PWA -> ESP32, JSON 命令
 *   RX notify  6e400003-...  ESP32 -> PWA, JSON 事件
 *
 * 命令 (PWA 写 TX): {"c":"send","x":"hi"} / {"c":"cfg","nm":"X","fq":433.92,"pw":10}
 *                   / {"c":"clear"} / {"c":"poll"}
 * 事件 (RX 通知):   {"t":"st",...状态} / {"t":"msg",...新消息} / {"t":"ob",...发件状态}
 *
 * 接线与 WiFi 版相同: SCK=5 MOSI=6 MISO=7 CSN=10 GDO0=3, VCC=3.3V.
 * 烧录: idf.py set-target esp32c3 && idf.py -p <PORT> flash monitor
 */
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "cJSON.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "store/config/ble_store_config.h"

#include "cc1101.h"

/* IDF v6 的 ble_store_config.h 只声明 read/write/delete, init 未导出声明
 * (实现在库内); 按 IDF 官方示例 ble_ancs 的做法在此本地声明. */
void ble_store_config_init(void);

static const char *TAG = "subgchat_ble";
#define DEV_NAME "SubG-Chat-BLE"
#define FW_VERSION "ble-1.0.2"

/* ---- UUID (小端字节序) ---- */
static const ble_uuid128_t svc_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e);
static const ble_uuid128_t tx_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e);
static const ble_uuid128_t rx_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e);

static uint16_t s_rx_val_handle;
static volatile uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static volatile bool s_subscribed = false;
static uint8_t s_own_addr_type = BLE_OWN_ADDR_PUBLIC;

/* ================= JSON 事件 ================= */
static void notify_json(const char *json)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_subscribed) return;
    size_t len = strlen(json);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(json, len);
    if (!om) return;
    int rc = ble_gattc_notify_custom(s_conn_handle, s_rx_val_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "notify failed rc=%d (mtu too small?)", rc);
        os_mbuf_free_chain(om);
    }
}

static void notify_obj(cJSON *obj)
{
    char *s = cJSON_PrintUnformatted(obj);
    if (s) { notify_json(s); free(s); }
}

static const char *state_name(int s)
{
    switch (s) {
        case CC_CHAT_QUEUED:  return "queued";
        case CC_CHAT_SENDING: return "sending";
        case CC_CHAT_ACKED:   return "acked";
        case CC_CHAT_FAILED:  return "failed";
        default:              return "idle";
    }
}

static void notify_status(void)
{
    cc1101_info_t i; cc1101_get_info(&i);
    char name[CC1101_CHAT_NAME_MAX + 1]; cc1101_chat_get_name(name, sizeof(name));
    cc1101_chat_outbox_t ob; cc1101_chat_outbox(&ob);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "t", "st");
    cJSON_AddBoolToObject(o, "present", i.present);
    cJSON_AddNumberToObject(o, "fq", i.freq_mhz);
    cJSON_AddNumberToObject(o, "pw", i.power_dbm);
    cJSON_AddStringToObject(o, "nm", name);
    cJSON_AddNumberToObject(o, "rssi", i.rssi_dbm);
    cJSON_AddBoolToObject(o, "rxon", i.rx_on);
    cJSON_AddNumberToObject(o, "rx", cc1101_chat_rx_count());
    cJSON *ob_j = cJSON_AddObjectToObject(o, "ob");
    cJSON_AddStringToObject(ob_j, "s", state_name(ob.state));
    cJSON_AddNumberToObject(ob_j, "k", ob.token);
    cJSON_AddNumberToObject(ob_j, "a", ob.attempts);
    cJSON_AddStringToObject(ob_j, "x", ob.text);
    notify_obj(o);
    cJSON_Delete(o);
}

static void notify_outbox(const cc1101_chat_outbox_t *ob)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "t", "ob");
    cJSON_AddStringToObject(o, "s", state_name(ob->state));
    cJSON_AddNumberToObject(o, "k", ob->token);
    cJSON_AddNumberToObject(o, "a", ob->attempts);
    cJSON_AddStringToObject(o, "x", ob->text);
    notify_obj(o);
    cJSON_Delete(o);
}

static void notify_message(const cc1101_chat_msg_t *m)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "t", "msg");
    cJSON_AddStringToObject(o, "f", m->from);
    cJSON_AddStringToObject(o, "x", m->text);
    cJSON_AddNumberToObject(o, "r", m->rssi_dbm);
    cJSON_AddNumberToObject(o, "l", m->lqi);
    cJSON_AddNumberToObject(o, "k", m->token);
    cJSON_AddNumberToObject(o, "age", m->age_ms);
    cJSON_AddBoolToObject(o, "legacy", m->legacy);
    notify_obj(o);
    cJSON_Delete(o);
}

/* ================= 命令处理 ================= */
static void handle_command(const char *json, int len)
{
    cJSON *root = cJSON_ParseWithLength(json, len);
    if (!root) { ESP_LOGW(TAG, "bad command json"); return; }
    cJSON *c = cJSON_GetObjectItem(root, "c");
    const char *cmd = cJSON_IsString(c) ? c->valuestring : "";

    if (!strcmp(cmd, "send")) {
        cJSON *x = cJSON_GetObjectItem(root, "x");
        if (cJSON_IsString(x)) {
            esp_err_t e = cc1101_chat_send(x->valuestring);
            ESP_LOGI(TAG, "send '%s' -> %s", x->valuestring, esp_err_to_name(e));
        }
        notify_status();
    } else if (!strcmp(cmd, "cfg")) {
        cJSON *nm = cJSON_GetObjectItem(root, "nm");
        cJSON *fq = cJSON_GetObjectItem(root, "fq");
        cJSON *pw = cJSON_GetObjectItem(root, "pw");
        if (cJSON_IsString(nm)) cc1101_chat_set_name(nm->valuestring);
        if (cJSON_IsNumber(fq)) cc1101_set_freq((float)fq->valuedouble);
        if (cJSON_IsNumber(pw)) cc1101_set_power((int)pw->valuedouble);
        notify_status();
    } else if (!strcmp(cmd, "clear")) {
        cc1101_chat_inbox_clear();
        notify_status();
    } else if (!strcmp(cmd, "poll")) {
        notify_status();
    }
    cJSON_Delete(root);
}

/* ================= GATT 访问回调 ================= */
static int gatt_tx_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        char buf[256];
        if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
        os_mbuf_copydata(ctxt->om, 0, len, buf);
        buf[len] = 0;
        handle_command(buf, len);
    }
    return 0;
}

static int gatt_rx_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    /* RX 特征仅用于 notify; 读操作返回空 */
    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &tx_uuid.u,
                .access_cb = gatt_tx_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &rx_uuid.u,
                .access_cb = gatt_rx_access,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_rx_val_handle,
            },
            {0}
        },
    },
    {0}
};

/* ================= GAP / 广播 ================= */
static void start_advertise(void);

static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                ESP_LOGI(TAG, "BLE connected handle=%u", s_conn_handle);
                /* 连接后请求更短间隔, 通知更及时 */
                struct ble_gap_upd_params params = {
                    .itvl_min = 24, .itvl_max = 48,   /* 30-60ms */
                    .latency = 0, .supervision_timeout = 400,
                };
                ble_gap_update_params(s_conn_handle, &params);
            } else {
                s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
                start_advertise();
            }
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE disconnected reason=%d", event->disconnect.reason);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_subscribed = false;
            start_advertise();
            break;
        case BLE_GAP_EVENT_SUBSCRIBE:
            if (event->subscribe.attr_handle == s_rx_val_handle) {
                s_subscribed = event->subscribe.cur_notify;
                ESP_LOGI(TAG, "RX subscribe notify=%d", s_subscribed);
                if (s_subscribed) notify_status();
            }
            break;
        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU updated conn=%u mtu=%d", event->mtu.conn_handle, event->mtu.value);
            break;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            start_advertise();
            break;
        default:
            break;
    }
    return 0;
}

static void start_advertise(void)
{
    /* 广播包上限 31 字节: flags(3)+UUID128(18)=21 放广播包;
     * 名字(15) 放扫描响应. 之前名字+UUID+flags=36 超限导致 adv_set_fields
     * 返回 EINVAL, 广播根本没启动 -> 手机搜不到设备. */
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) { ESP_LOGE(TAG, "adv_set_fields rc=%d", rc); return; }

    struct ble_hs_adv_fields rsp = {0};
    rsp.name = (uint8_t *)DEV_NAME;
    rsp.name_len = strlen(DEV_NAME);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) ESP_LOGW(TAG, "adv_rsp_set_fields rc=%d", rc);

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "adv_start rc=%d", rc);
    else ESP_LOGI(TAG, "advertising as '%s' (addr_type=%u)", DEV_NAME, s_own_addr_type);
}

static void on_sync(void)
{
    ble_att_set_preferred_mtu(247);
    /* 自动选地址类型: C3 可能无公共地址, 硬编码 PUBLIC 会 adv_start 失败 */
    int rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_hs_id_infer_auto rc=%d, fallback PUBLIC", rc);
        s_own_addr_type = BLE_OWN_ADDR_PUBLIC;
    }
    start_advertise();
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE host reset reason=%d", reason);
}

static void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* ================= 桥接任务: 收件箱/发件状态 -> BLE 通知 ================= */
static void bridge_task(void *arg)
{
    uint32_t last_rx_count = 0;
    int last_out_state = -1;
    uint32_t last_out_token = 0;
    int64_t last_status_ms = 0;
    int64_t last_alive_ms = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
        int64_t now_ms = esp_timer_get_time() / 1000;
        /* 心跳: 无论是否连接都每 5s 打一行, 便于确认固件存活/广播状态 */
        if (now_ms - last_alive_ms > 5000) {
            ESP_LOGI(TAG, "alive fw=%s conn=%u sub=%d present=%d",
                     FW_VERSION, s_conn_handle, s_subscribed, cc1101_present());
            last_alive_ms = now_ms;
        }
        if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_subscribed) continue;

        uint32_t rc = cc1101_chat_rx_count();
        if (rc != last_rx_count) {
            static cc1101_chat_msg_t msgs[CC1101_CHAT_INBOX];
            int n = cc1101_chat_inbox(msgs, CC1101_CHAT_INBOX);
            int newn = (int)(rc - last_rx_count);
            if (newn > n) newn = n;
            for (int i = n - newn; i < n; i++) notify_message(&msgs[i]);
            last_rx_count = rc;
        }

        cc1101_chat_outbox_t ob;
        cc1101_chat_outbox(&ob);
        if ((int)ob.state != last_out_state || ob.token != last_out_token) {
            notify_outbox(&ob);
            last_out_state = ob.state;
            last_out_token = ob.token;
        }

        int64_t now = esp_timer_get_time() / 1000;
        if (now - last_status_ms > 2000) {
            notify_status();
            last_status_ms = now;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "==== app_main enter, fw=%s ====", FW_VERSION);
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    cc1101_init();   /* 检测不到模块不影响 BLE */

    err = nimble_port_init();
    ESP_LOGI(TAG, "nimble_port_init -> %s", esp_err_to_name(err));
    ESP_ERROR_CHECK(err);
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.gatts_register_cb = NULL;
    ble_hs_cfg.store_read_cb = ble_store_config_read;
    ble_hs_cfg.store_write_cb = ble_store_config_write;
    ble_hs_cfg.store_delete_cb = ble_store_config_delete;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(gatt_svcs));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(gatt_svcs));
    ble_svc_gap_device_name_set(DEV_NAME);
    ble_store_config_init();

    nimble_port_freertos_init(ble_host_task);
    xTaskCreate(bridge_task, "ble_bridge", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "SubG-Chat BLE bridge started");
}