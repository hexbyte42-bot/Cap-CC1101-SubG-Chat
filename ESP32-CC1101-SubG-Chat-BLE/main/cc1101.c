/* CC1101 驱动 (ESP-IDF 原生 SPI) —— 仅聊天模式, 与 Cap-CC1101-SubG-Chat 互通.
 * 由 sg90/idf/main/cc1101.c 剥离而来: 去掉数据包模式与遥控学码, 只保留聊天引擎.
 * SPI 事务格式与上电复位时序参考 TI 数据手册 19.1 节; PA 功率表与 Zero 端应用一致.
 *
 * FIFO 口径: 写 TXFIFO 单字节=0x3F 写, 突发=0x7F; 读 RXFIFO 单字节=0xBF, 突发=0xFF.
 * 状态寄存器读 = 地址|0xC0; 配置寄存器读 = 地址|0x80, 写 = 地址本身.
 */
#include "cc1101.h"
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs.h"

static const char *TAG = "cc1101";

/* 接线 (避开 USB 18/19, UART 20/21, BOOT 9, 启动绑带 2/8, LED/Flash 12/13) */
#define PIN_SCK   5
#define PIN_MOSI  6
#define PIN_MISO  7
#define PIN_CS    10
#define PIN_GDO0  3

/* 配置寄存器 */
#define R_IOCFG2   0x00
#define R_IOCFG0   0x02
#define R_SYNC1    0x04
#define R_SYNC0    0x05
#define R_PKTLEN   0x06
#define R_PKTCTRL1 0x07
#define R_PKTCTRL0 0x08
#define R_ADDR     0x09
#define R_CHANNR   0x0A
#define R_FSCTRL1  0x0B
#define R_FSCTRL0  0x0C
#define R_FREQ2    0x0D
#define R_FREQ1    0x0E
#define R_FREQ0    0x0F
#define R_MDMCFG4  0x10
#define R_MDMCFG3  0x11
#define R_MDMCFG2  0x12
#define R_MDMCFG1  0x13
#define R_MDMCFG0  0x14
#define R_DEVIATN  0x15
#define R_MCSM2    0x16
#define R_MCSM1    0x17
#define R_MCSM0    0x18
#define R_FOCCFG   0x19
#define R_BSCFG    0x1A
#define R_AGCCTRL2 0x1B
#define R_AGCCTRL1 0x1C
#define R_AGCCTRL0 0x1D
#define R_FREND1   0x21
#define R_FREND0   0x22
#define R_FSCAL3   0x23
#define R_FSCAL2   0x24
#define R_FSCAL1   0x25
#define R_FSCAL0   0x26
#define R_FSTEST   0x29
#define R_TEST2    0x2C
#define R_TEST1    0x2D
#define R_TEST0    0x2E
#define R_PATABLE  0x3E
#define R_FIFO     0x3F
/* 状态寄存器 */
#define S_PARTNUM   0x30
#define S_VERSION   0x31
#define S_RSSI      0x34
#define S_MARCSTATE 0x35
#define S_RXBYTES   0x3B
/* 命令选通 */
#define ST_SRES  0x30
#define ST_SRX   0x34
#define ST_STX   0x35
#define ST_SIDLE 0x36
#define ST_SFRX  0x3A
#define ST_SFTX  0x3B

#define MARC_RX   0x0D

static spi_device_handle_t s_spi;
static SemaphoreHandle_t s_lock;
static bool s_present;
static uint8_t s_partnum, s_version;
static float s_freq = 433.92f;
static int s_power = 10;
static bool s_rx_on = true;

static const uint8_t PA_315[8]  = {0x12,0x0D,0x1C,0x34,0x51,0x85,0xCB,0xC2};
static const uint8_t PA_433[8]  = {0x12,0x0E,0x1D,0x34,0x60,0x84,0xC8,0xC0};
static const uint8_t PA_868[10] = {0x03,0x17,0x1D,0x26,0x37,0x50,0x86,0xCD,0xC5,0xC0};
static const uint8_t PA_915[10] = {0x03,0x0E,0x1E,0x27,0x38,0x8E,0x84,0xCC,0xC3,0xC0};
/* 各表档位对应的 dBm (868/915 表 10 档, 后两档为 11/12 近似) */
static const int PA_DBM8[8]   = {-30,-20,-15,-10,0,5,7,10};
static const int PA_DBM10[10] = {-30,-20,-15,-10,-6,0,5,7,10,12};

/* ---------------- SPI 底层 (手动 CS, 事务前等 SO 拉低) ---------------- */
static bool wait_miso_low(int timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_MISO) != 0) {
        if ((esp_timer_get_time() - t0) / 1000 > timeout_ms) return false;
        vTaskDelay(1);
    }
    return true;
}

static void spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    gpio_set_level(PIN_CS, 0);
    wait_miso_low(20);
    spi_transaction_t t = { .length = len * 8, .tx_buffer = tx, .rx_buffer = rx };
    spi_device_polling_transmit(s_spi, &t);
    gpio_set_level(PIN_CS, 1);
}

static void wr_reg(uint8_t addr, uint8_t val)
{
    uint8_t tx[2] = { addr, val };
    spi_xfer(tx, NULL, 2);
}

static uint8_t rd_reg(uint8_t addr) /* 单读: addr|0x80 (含 RXFIFO 首字节) */
{
    uint8_t tx[2] = { (uint8_t)(addr | 0x80), 0 };
    uint8_t rx[2] = { 0, 0 };
    spi_xfer(tx, rx, 2);
    return rx[1];
}

static uint8_t rd_status(uint8_t addr) /* 状态寄存器: addr|0xC0 */
{
    uint8_t tx[2] = { (uint8_t)(addr | 0xC0), 0 };
    uint8_t rx[2] = { 0, 0 };
    spi_xfer(tx, rx, 2);
    return rx[1];
}

static void strobe(uint8_t s) { spi_xfer(&s, NULL, 1); }

static void burst_xfer(uint8_t hdr, const uint8_t *tx, uint8_t *rx, size_t len)
{
    uint8_t *txz = NULL;
    if (!tx) txz = calloc(len, 1);
    gpio_set_level(PIN_CS, 0);
    wait_miso_low(20);
    spi_transaction_t t1 = { .length = 8, .tx_buffer = &hdr };
    spi_device_polling_transmit(s_spi, &t1);
    spi_transaction_t t2 = { .length = len * 8, .tx_buffer = tx ? tx : txz, .rx_buffer = rx };
    spi_device_polling_transmit(s_spi, &t2);
    gpio_set_level(PIN_CS, 1);
    free(txz);
}

static void wr_burst(uint8_t addr, const uint8_t *buf, size_t len) { burst_xfer(addr | 0x40, buf, NULL, len); }
static void rd_burst(uint8_t addr, uint8_t *buf, size_t len)      { burst_xfer(addr | 0xC0, NULL, buf, len); }

/* ---------------- 射频配置 ---------------- */
static int rssi_convert(uint8_t raw)
{
    int r = raw;
    return (r >= 128) ? (r - 256) / 2 - 74 : r / 2 - 74;
}

static void apply_pa(void)
{
    const uint8_t *tab; const int *dbm; int n;
    if (s_freq >= 300 && s_freq <= 348)      { tab = PA_315; dbm = PA_DBM8;  n = 8; }
    else if (s_freq >= 378 && s_freq <= 464) { tab = PA_433; dbm = PA_DBM8;  n = 8; }
    else if (s_freq >= 779 && s_freq < 900)  { tab = PA_868; dbm = PA_DBM10; n = 10; }
    else if (s_freq >= 900 && s_freq <= 928) { tab = PA_915; dbm = PA_DBM10; n = 10; }
    else return;
    int idx = 0;
    for (int i = 0; i < n; i++) if (s_power >= dbm[i]) idx = i;
    uint8_t pat[8] = {0};
    pat[0] = tab[idx];  /* 2-FSK: [0]=发射电平 (不能是 ASK 的 [0]=关断) */
    wr_burst(R_PATABLE, pat, 8);
}

/* 按频段写 FSCTRL0 校准偏移 (SmartRC Calibrate 同源; TEST0 由 chat_fix_tail_regs 兜底) */
static void calibrate(void)
{
    static const int clb[4][2] = {{24,28},{31,38},{65,76},{77,79}};
    int band; float lo, hi;
    if (s_freq >= 300 && s_freq <= 348)      { band = 0; lo = 300; hi = 348; }
    else if (s_freq >= 378 && s_freq <= 464) { band = 1; lo = 378; hi = 464; }
    else if (s_freq >= 779 && s_freq < 900)  { band = 2; lo = 779; hi = 899; }
    else if (s_freq >= 900 && s_freq <= 928) { band = 3; lo = 900; hi = 928; }
    else return;
    int ofs = clb[band][0] + (int)((s_freq - lo) * (clb[band][1] - clb[band][0]) / (hi - lo));
    wr_reg(R_FSCTRL0, (uint8_t)ofs);
}

static void apply_freq(void)
{
    uint32_t f = (uint32_t)(s_freq * 65536.0f / 26.0f);
    wr_reg(R_FREQ2, (f >> 16) & 0xFF);
    wr_reg(R_FREQ1, (f >> 8) & 0xFF);
    wr_reg(R_FREQ0, f & 0xFF);
    calibrate();
    apply_pa();
}

/* FIX (实测保留): 聊天模式关键尾部寄存器统一重写, 防被 calibrate 等路径改回
 * 复位/包模式值 (TEST2/1/0=0x81/0x35/0x09 时曾有载波但无 SFD/sync, rxbytes=0).
 * 任何会动到这些寄存器的操作 (配置/改频率/进 RX) 之后都要调它. */
static void chat_fix_tail_regs(void)
{
    wr_reg(R_TEST2, 0x88);
    wr_reg(R_TEST1, 0x31);
    wr_reg(R_TEST0, 0x0B);
    wr_reg(R_PKTCTRL1, 0x6C);  /* PQT=3 + 状态字节 + CRC_AUTOFLUSH (坏包硬件自丢) */
    wr_reg(R_IOCFG2, 0x2E);
    wr_reg(R_FSCAL1, 0x00);
}

/* 聊天模式寄存器配置 (与 Zero 端应用对齐, 含实测修正):
 * 2-FSK, 2.4kbps (MDMCFG4 低 4 位=6 / MDMCFG3=0x83), 频偏 25.4kHz (DEVIATN=0x40),
 * 同步字 0x12AD 16/16, 变长包 + CRC + 状态字节, PQT=3, 无地址过滤.
 * FIX v2 (间歇丢同步): BW 58k->FOC±14.5k / 102k->±25k 仍边际, 放宽到 ~203kHz
 * (MDMCFG4=0x86, FOC±50k) 覆盖晶振相对差 ~15.3kHz 并留裕量 (Zero 端同为 203k).
 * FIX v2: 前导 2->4 字节 (MDMCFG1=0x20), 给对端 FOC/位同步更多收敛时间. */
static void config_chat_regs(void)
{
    wr_reg(R_FSCTRL1, 0x0C);  /* IF ~305kHz; 复位默认 0x0F => IF~381k 超出信道滤波器 -> 聋 */
    wr_reg(R_FSCTRL0, 0x00);
    apply_freq();
    wr_reg(R_SYNC1, 0x12);
    wr_reg(R_SYNC0, 0xAD);
    wr_reg(R_MDMCFG4, 0x86);  /* BW ~203kHz + DRATE_E=6 */
    wr_reg(R_MDMCFG3, 0x83);  /* DRATE_M -> 2.4kbps */
    wr_reg(R_MDMCFG2, 0x02);  /* 2-FSK, DC 滤波开, 无曼彻斯特, 同步 16/16 */
    wr_reg(R_MDMCFG1, 0x20);  /* 前导 4 字节 */
    wr_reg(R_MDMCFG0, 0xF8);
    wr_reg(R_CHANNR, 0x00);
    wr_reg(R_DEVIATN, 0x40);  /* 25.4kHz */
    wr_reg(R_FREND1, 0x56);
    wr_reg(R_FREND0, 0x10);
    wr_reg(R_MCSM2, 0x07);
    /* FIX (接收几乎全败的真因): RXOFF_MODE 必须=RX(3), TXOFF=RX(3) => 0x3C.
     * 若 RXOFF=IDLE, 每收完一包电台回 IDLE, rx_task 读 FIFO 前发现 MARC!=RX
     * 会 enter_rx() 把刚收的包丢掉. */
    wr_reg(R_MCSM1, 0x3C);
    wr_reg(R_MCSM0, 0x10);    /* IDLE->RX/TX 自动校准 */
    wr_reg(R_FOCCFG, 0x1D);
    wr_reg(R_BSCFG, 0x1C);
    wr_reg(R_AGCCTRL2, 0xC7);
    wr_reg(R_AGCCTRL1, 0x00);
    wr_reg(R_AGCCTRL0, 0xB0);
    wr_reg(R_FSCAL3, 0xE9);
    wr_reg(R_FSCAL2, 0x2A);
    wr_reg(R_FSCAL1, 0x00);
    wr_reg(R_FSCAL0, 0x1F);
    wr_reg(R_FSTEST, 0x59);
    wr_reg(R_PKTCTRL0, 0x05); /* 普通 FIFO, 变长包 + CRC */
    wr_reg(R_ADDR, 0x00);
    wr_reg(R_PKTLEN, CC1101_MAX_PAYLOAD);
    wr_reg(R_IOCFG0, 0x06);   /* GDO0: 同步字锁定到整包结束 */
    chat_fix_tail_regs();     /* 兜底: apply_freq/calibrate 可能改掉 TEST0 等; 含 PKTCTRL1=0x6C */
}

static void enter_rx(void)
{
    chat_fix_tail_regs();
    strobe(ST_SIDLE);
    strobe(ST_SFRX);
    strobe(ST_SRX);
}

/* 上电复位 (数据手册 19.1) */
static void chip_reset(void)
{
    gpio_set_level(PIN_CS, 0);
    esp_rom_delay_us(10);
    gpio_set_level(PIN_CS, 1);
    esp_rom_delay_us(40);
    gpio_set_level(PIN_CS, 0);
    if (wait_miso_low(100)) {
        uint8_t s = ST_SRES;
        spi_transaction_t t = { .length = 8, .tx_buffer = &s };
        spi_device_polling_transmit(s_spi, &t);
    }
    wait_miso_low(100);
    gpio_set_level(PIN_CS, 1);
}

/* ================= 聊天引擎 ================= */
static SemaphoreHandle_t s_chat_lock;
static char s_chat_name[CC1101_CHAT_NAME_MAX + 1] = "ESP32C3";
static cc1101_chat_msg_t s_inbox[CC1101_CHAT_INBOX];
static uint32_t s_inbox_ts[CC1101_CHAT_INBOX];
static int s_inbox_head = 0, s_inbox_n = 0;
static cc1101_chat_outbox_t s_outbox;
static uint32_t s_recent_tokens[64];
static int s_recent_head = 0;
static uint32_t s_chat_rx_count = 0;
static uint32_t s_token_counter = 0;
static uint32_t s_chat_tx_frames = 0;   /* GDO0 完整走完一轮的发射帧数 */
static int      s_chat_tx_last_err = 0; /* 0 正常, 1 未启动, 2 未完成, 3 TXFIFO 下溢 */
static uint8_t  s_chat_tx_last_marc = 0;
static uint32_t s_gdo_high_since = 0;   /* GDO0 持续高的起始 ms, 0=当前不高 */
static uint32_t s_last_rx_activity = 0; /* 最近一次收到完整包的 ms */
static uint32_t s_nonrx_since = 0;      /* MARC 连续非 RX 的起始 ms, 0=当前是 RX */

/* 干净复位 RX: 必须先经 IDLE 再 flush. TI 规定 SFRX 只能在 IDLE/溢出态发出;
 * 在活跃接收中 flush (旧代码读完一包就 SFRX+SRX, 撞上对端连发 ACK 的下一帧)
 * 可能锁死解调器且 MARCSTATE 仍显示 RX, 常规恢复路径永不触发 ——
 * 实测 "burst 失聪、自己发一次才恢复" 的真因. */
static void clean_rx_reset(void)
{
    strobe(ST_SIDLE);
    strobe(ST_SFRX);
    strobe(ST_SRX);
    s_gdo_high_since = 0;
}

/* 聊天帧发送: 发完按 s_rx_on 回 RX. 返回错误并记日志 —— GDO0 超时
 * (射频根本没启动/没发完) 不能被静默吞掉, 否则空口没东西也无从定位. */
static esp_err_t chat_tx_frame(const uint8_t *data, int len)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    /* 简单 LBT: 信道上有载波就退避, 减少与对端帧的半双工碰撞 (实测存在).
     * RSSI 只在 RX 态有效; 噪声底约 -86, 有帧时跳到 -20 量级, 门限取 -75. */
    if (s_rx_on) {
        for (int i = 0; i < 6; i++) {
            if (rssi_convert(rd_status(S_RSSI)) < -75) break;
            vTaskDelay(pdMS_TO_TICKS(20 + (int)(esp_timer_get_time() % 30)));
        }
    }
    strobe(ST_SIDLE);
    strobe(ST_SFTX);
    wr_reg(R_FIFO, (uint8_t)len);
    wr_burst(R_FIFO, data, len);
    strobe(ST_STX);
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_GDO0) == 0 && (esp_timer_get_time() - t0) / 1000 < 500) vTaskDelay(1);
    bool started = gpio_get_level(PIN_GDO0) != 0;
    t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_GDO0) != 0 && (esp_timer_get_time() - t0) / 1000 < 500) vTaskDelay(1);
    bool finished = gpio_get_level(PIN_GDO0) == 0;
    uint8_t marc = rd_status(S_MARCSTATE) & 0x1F;
    strobe(ST_SFTX);
    if (s_rx_on) {
        enter_rx();
        /* 等芯片真正进 RX (校准完成) 再返回, 避免后续轮询在校准态反复复位 */
        int64_t tr = esp_timer_get_time();
        while ((rd_status(S_MARCSTATE) & 0x1F) != MARC_RX &&
               (esp_timer_get_time() - tr) / 1000 < 50) vTaskDelay(1);
    }
    xSemaphoreGive(s_lock);
    s_chat_tx_last_marc = marc;
    if (!started) {
        s_chat_tx_last_err = 1;
        ESP_LOGE(TAG, "chat TX failed: GDO0 never asserted (radio did not start TX), MARCSTATE=0x%02X", marc);
        return ESP_FAIL;
    }
    if (!finished) {
        s_chat_tx_last_err = 2;
        ESP_LOGE(TAG, "chat TX failed: GDO0 never deasserted (TX did not finish), MARCSTATE=0x%02X", marc);
        return ESP_FAIL;
    }
    if (marc == 0x16) {
        s_chat_tx_last_err = 3;
        ESP_LOGE(TAG, "chat TX failed: TXFIFO underflow");
        return ESP_FAIL;
    }
    s_chat_tx_last_err = 0;
    s_chat_tx_frames++;
    return ESP_OK;
}

/* 尝试从 RX FIFO 读出一整包 (含 2 字节状态); 无完整包返回 false. 内部自管 s_lock.
 * 纪律: 正在收包 (GDO0 高) 时绝不动 FIFO; 读完不无条件 flush, 剩余字节留待下轮;
 * 需要 flush 时一律经 IDLE (clean_rx_reset), 杜绝活跃接收中 SFRX 锁死. */
static bool chat_fifo_read(uint8_t *buf, int *out_len, uint8_t status[2])
{
    bool got = false;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint8_t marc = rd_status(S_MARCSTATE) & 0x1F;
    if (marc != MARC_RX) {
        /* 溢出/下溢: 立即复位. 其余非 RX (校准 0x03-0x0C 等过渡态) 先等它完成,
         * 不能一见非 RX 就 enter_rx —— 那会每 5ms 打断校准, 芯片永远卡在
         * STARTCAL(0x08) 进不了 RX (实测 ACK 全丢的真因). 只有连续 >50ms
         * 非 RX 才判为卡死并复位. */
        if (marc == 0x11 || marc == 0x16) {
            enter_rx();
            s_nonrx_since = 0;
        } else {
            if (s_nonrx_since == 0) s_nonrx_since = now ? now : 1;
            else if (now - s_nonrx_since > 50) { enter_rx(); s_nonrx_since = 0; }
        }
        xSemaphoreGive(s_lock);
        return false;
    }
    s_nonrx_since = 0;
    uint8_t rxb = rd_status(S_RXBYTES);
    if (rxb & 0x80) { clean_rx_reset(); xSemaphoreGive(s_lock); return false; }  /* 溢出 */
    uint8_t n = rxb & 0x7F;
    if (gpio_get_level(PIN_GDO0) != 0) {
        /* 整包未收完: 不动 FIFO. 最长合法包 (61+3)B*8/2400 + 前导 ≈ 227ms;
         * 超过 350ms 仍不结束 = 长度字节损坏的半包, 会吞掉后续所有重试, 复位. */
        s_last_rx_activity = now;  /* 看到射频活动, 刷新看门狗基准 */
        if (s_gdo_high_since == 0) s_gdo_high_since = now ? now : 1;
        else if (now - s_gdo_high_since > 350) {
            ESP_LOGW(TAG, "RX stuck: GDO0 high %lu ms (corrupt length?), clean reset",
                     (unsigned long)(now - s_gdo_high_since));
            clean_rx_reset();
        }
        xSemaphoreGive(s_lock);
        return false;
    }
    s_gdo_high_since = 0;
    if (n == 0) { xSemaphoreGive(s_lock); return false; }
    uint8_t len = rd_reg(R_FIFO);
    if (len < 1 || len > CC1101_MAX_PAYLOAD || n < (uint8_t)(1 + len + 2)) {
        /* GDO0 已低但字节不够: 截断包/垃圾 (发送方中途 aborted), 安全清掉 */
        clean_rx_reset();
        xSemaphoreGive(s_lock);
        return false;
    }
    rd_burst(R_FIFO, buf, len);
    rd_burst(R_FIFO, status, 2);
    *out_len = len;
    got = true;
    s_last_rx_activity = now;
    /* 不 flush: 对端连发的下一帧 (如 3x ACK) 可能已在 FIFO/空中, 留给下轮读 */
    xSemaphoreGive(s_lock);
    return got;
}

static void sanitize_copy(char *dst, const uint8_t *src, int len, int cap)
{
    int m = len < cap - 1 ? len : cap - 1;
    for (int i = 0; i < m; i++) dst[i] = (src[i] >= 0x20 && src[i] <= 0x7E) ? (char)src[i] : '.';
    dst[m] = 0;
}

static void chat_store_msg(const char *from, const uint8_t *text, int tlen, bool legacy,
                           uint32_t token, int rssi, int lqi)
{
    if (!s_chat_lock) return;
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    cc1101_chat_msg_t *m = &s_inbox[s_inbox_head];
    memset(m, 0, sizeof(*m));
    m->legacy = legacy;
    strncpy(m->from, from, CC1101_CHAT_NAME_MAX);
    sanitize_copy(m->text, text, tlen, CC1101_CHAT_MAX_TEXT + 1);
    m->token = token;
    m->rssi_dbm = rssi;
    m->lqi = lqi;
    s_inbox_ts[s_inbox_head] = (uint32_t)(esp_timer_get_time() / 1000);
    s_inbox_head = (s_inbox_head + 1) % CC1101_CHAT_INBOX;
    if (s_inbox_n < CC1101_CHAT_INBOX) s_inbox_n++;
    s_chat_rx_count++;
    xSemaphoreGive(s_chat_lock);
    ESP_LOGI(TAG, "chat RX from=%s len=%d rssi=%d token=0x%06lX%s",
             from[0] ? from : "?", tlen, rssi, (unsigned long)token, legacy ? " legacy" : "");
}

static bool chat_token_seen(uint32_t tok)
{
    for (int i = 0; i < 64; i++) if (s_recent_tokens[i] == tok) return true;
    return false;
}

static void chat_token_remember(uint32_t tok)
{
    s_recent_tokens[s_recent_head] = tok;
    s_recent_head = (s_recent_head + 1) % 64;
}

/* 处理一帧; in_send 时若是等的那条 ACK 则置 *got_ack. 数据帧 (含重复) 一律回 ACK */
static void chat_process_frame(const uint8_t *data, int len, int rssi, uint8_t lqi_byte,
                               bool in_send, uint32_t expect_token, bool *got_ack)
{
    if (!(lqi_byte & 0x80)) {  /* CRC 错, 对端同样丢弃 */
        if (in_send) ESP_LOGW(TAG, "ACK wait: frame discarded bad CRC (len=%d rssi=%d)", len, rssi);
        return;
    }
    int lqi = lqi_byte & 0x7F;
    if (len >= 2 && data[0] == 0xC3 && data[1] == 0xA1) {  /* ACK 帧 */
        if (len == 5 && in_send) {
            uint32_t tok = ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 8) | data[4];
            ESP_LOGI(TAG, "ACK wait: got ACK token=0x%06lX expect=0x%06lX %s",
                     (unsigned long)tok, (unsigned long)expect_token,
                     tok == expect_token ? "MATCH" : "stale");
            if (tok == expect_token && got_ack) *got_ack = true;
        }
        return;
    }
    if (len > 5 && data[0] == 0xC3 && data[1] == 0xD1) {  /* 数据帧 (len==5 是畸形空帧, 对端也不 ACK) */
        uint32_t tok = ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 8) | data[4];
        const uint8_t *pl = data + 5;
        int plen = len - 5;
        char from[CC1101_CHAT_NAME_MAX + 1] = "";
        if ((pl[0] & 0x80) && (pl[0] & 0x7F) >= 1 && (pl[0] & 0x7F) <= CC1101_CHAT_NAME_MAX &&
            plen > 1 + (pl[0] & 0x7F)) {
            int nl = pl[0] & 0x7F;
            bool printable = true;
            for (int i = 0; i < nl; i++) if (pl[1 + i] < 0x20 || pl[1 + i] > 0x7E) printable = false;
            if (printable) {
                memcpy(from, pl + 1, nl);
                from[nl] = 0;
                pl += 1 + nl;
                plen -= 1 + nl;
            }
        }
        if (!chat_token_seen(tok)) {
            chat_token_remember(tok);
            chat_store_msg(from, pl, plen, false, tok, rssi, lqi);
        } else {
            ESP_LOGI(TAG, "chat RX duplicate token=0x%06lX (still ACK)", (unsigned long)tok);
        }
        /* 对端在发完后 240ms 才回 ACK 是为了让发送方切回 RX; 我方照做.
         * ACK 连发 3 次 (间隔 120ms, 与 Zero 端 5f51cf4 对齐): 短帧在边际链路
         * 上易丢, 实测单发 ACK 曾连丢 2 次导致对端重传 3 轮. */
        vTaskDelay(pdMS_TO_TICKS(240));
        uint8_t ack[5] = {0xC3, 0xA1, (uint8_t)(tok >> 16), (uint8_t)(tok >> 8), (uint8_t)tok};
        for (int r = 0; r < 3; r++) {
            chat_tx_frame(ack, 5);
            if (r < 2) vTaskDelay(pdMS_TO_TICKS(120));
        }
        return;
    }
    if (len >= 2 && data[0] == 0xC3 && (data[1] == 0xD1 || data[1] == 0xA1)) return;  /* 畸形 C3 帧丢弃 */
    chat_store_msg("", data, len, true, 0, rssi, lqi);  /* 老式裸帧: 存下, 不回 ACK */
}

static void chat_do_send(void)
{
    uint32_t tok;
    char text[CC1101_CHAT_MAX_TEXT + 1];
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    tok = s_outbox.token;
    strncpy(text, s_outbox.text, sizeof(text));
    s_outbox.state = CC_CHAT_SENDING;
    xSemaphoreGive(s_chat_lock);

    uint8_t frame[5 + CC1101_CHAT_MAX_TEXT];
    int fl = 0;
    frame[fl++] = 0xC3; frame[fl++] = 0xD1;
    frame[fl++] = (uint8_t)(tok >> 16); frame[fl++] = (uint8_t)(tok >> 8); frame[fl++] = (uint8_t)tok;
    int nl = strlen(s_chat_name);
    if (nl > 0) { frame[fl++] = (uint8_t)(0x80 | nl); memcpy(frame + fl, s_chat_name, nl); fl += nl; }
    int tl = strlen(text);
    memcpy(frame + fl, text, tl); fl += tl;

    bool acked = false;
    for (int attempt = 1; attempt <= 5 && !acked; attempt++) {
        xSemaphoreTake(s_chat_lock, portMAX_DELAY);
        s_outbox.attempts = attempt;
        xSemaphoreGive(s_chat_lock);
        ESP_LOGI(TAG, "chat TX attempt %d/5 token=0x%06lX len=%d", attempt, (unsigned long)tok, fl);
        if (chat_tx_frame(frame, fl) != ESP_OK) continue;  /* 射频没发出去: 不等 ACK, 直接下一次 */
        int64_t deadline = esp_timer_get_time() + 1800 * 1000LL;
        s_last_rx_activity = (uint32_t)(esp_timer_get_time() / 1000);  /* 本次 ACK 窗口活动基准 */
        while (!acked && esp_timer_get_time() < deadline) {
            uint8_t buf[CC1101_MAX_PAYLOAD], st[2];
            int len = 0;
            if (chat_fifo_read(buf, &len, st)) {
                chat_process_frame(buf, len, rssi_convert(st[0]), st[1], true, tok, &acked);
            } else {
                /* 不再按“静默”定时复位: ACK 等待期静默是正常的 (对端 240ms 后才回),
                 * 定时 enter_rx 反而打断接收/校准. 卡死恢复交给 chat_fifo_read
                 * 的 >50ms 非 RX 判定. */
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        }
        if (!acked && attempt < 5) {
            int backoff = 80 + (int)((tok ^ ((uint32_t)attempt * 0x45D9F3u)) % 121);
            vTaskDelay(pdMS_TO_TICKS(backoff));
        }
    }
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    s_outbox.state = acked ? CC_CHAT_ACKED : CC_CHAT_FAILED;
    xSemaphoreGive(s_chat_lock);
    ESP_LOGI(TAG, "chat TX token=0x%06lX -> %s", (unsigned long)tok, acked ? "ACKED" : "no ACK after 5 attempts");
}

/* rx_task 每轮调用: 先处理排队发送, 否则收一帧 */
static void chat_engine_step(void)
{
    bool queued = false;
    if (s_chat_lock) {
        xSemaphoreTake(s_chat_lock, portMAX_DELAY);
        queued = (s_outbox.state == CC_CHAT_QUEUED);
        xSemaphoreGive(s_chat_lock);
    }
    if (queued) { chat_do_send(); return; }
    uint8_t buf[CC1101_MAX_PAYLOAD], st[2];
    int len = 0;
    if (chat_fifo_read(buf, &len, st)) {
        chat_process_frame(buf, len, rssi_convert(st[0]), st[1], false, 0, NULL);
        return;
    }
    /* 兜底: 30s 无任何接收活动时干净重进一次 RX, 防未知原因的静默锁死.
     * 撞上正在入站的帧概率极低, 且对端有 5 次重试兜底. */
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (now - s_last_rx_activity > 30000) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        enter_rx();
        xSemaphoreGive(s_lock);
        s_last_rx_activity = now;
    }
}

esp_err_t cc1101_chat_set_name(const char *name)
{
    int n = name ? (int)strlen(name) : 0;
    if (n < 1 || n > CC1101_CHAT_NAME_MAX) return ESP_ERR_INVALID_ARG;
    for (int i = 0; i < n; i++) if (name[i] < 0x20 || name[i] > 0x7E) return ESP_ERR_INVALID_ARG;
    strcpy(s_chat_name, name);
    nvs_handle_t nv;
    if (nvs_open("cc1101", NVS_READWRITE, &nv) == ESP_OK) {
        nvs_set_str(nv, "chatname", s_chat_name);
        nvs_commit(nv);
        nvs_close(nv);
    }
    return ESP_OK;
}

void cc1101_chat_get_name(char *out, size_t len)
{
    if (len == 0) return;
    strncpy(out, s_chat_name, len - 1);
    out[len - 1] = 0;
}

esp_err_t cc1101_chat_send(const char *text)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (!text) return ESP_ERR_INVALID_ARG;
    int tl = (int)strlen(text);
    int nl = (int)strlen(s_chat_name);
    if (tl < 1 || tl + (nl ? 1 + nl : 0) > CC1101_CHAT_MAX_TEXT) return ESP_ERR_INVALID_ARG;
    for (int i = 0; i < tl; i++) if (text[i] < 0x20 || text[i] > 0x7E) return ESP_ERR_INVALID_ARG;
    if (!s_chat_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    if (s_outbox.state == CC_CHAT_QUEUED || s_outbox.state == CC_CHAT_SENDING) {
        xSemaphoreGive(s_chat_lock);
        return ESP_ERR_INVALID_STATE;  /* 上一条还在发 */
    }
    uint32_t tok = (uint32_t)(esp_timer_get_time() >> 4) ^ (++s_token_counter * 0x9E3779u);
    tok &= 0xFFFFFF;
    if (tok == 0) tok = 1;
    memset(&s_outbox, 0, sizeof(s_outbox));
    s_outbox.state = CC_CHAT_QUEUED;
    s_outbox.token = tok;
    strncpy(s_outbox.text, text, sizeof(s_outbox.text) - 1);
    xSemaphoreGive(s_chat_lock);
    return ESP_OK;
}

int cc1101_chat_inbox(cc1101_chat_msg_t *out, int max)
{
    if (!s_chat_lock || !out || max <= 0) return 0;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    int cnt = s_inbox_n < max ? s_inbox_n : max;
    int start = (s_inbox_head - s_inbox_n + CC1101_CHAT_INBOX) % CC1101_CHAT_INBOX;
    int skip = s_inbox_n - cnt;
    for (int i = 0; i < cnt; i++) {
        int idx = (start + skip + i) % CC1101_CHAT_INBOX;
        out[i] = s_inbox[idx];
        out[i].age_ms = now - s_inbox_ts[idx];
    }
    xSemaphoreGive(s_chat_lock);
    return cnt;
}

void cc1101_chat_inbox_clear(void)
{
    if (!s_chat_lock) return;
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    s_inbox_head = 0;
    s_inbox_n = 0;
    xSemaphoreGive(s_chat_lock);
}

void cc1101_chat_outbox(cc1101_chat_outbox_t *out)
{
    if (!s_chat_lock) { memset(out, 0, sizeof(*out)); return; }
    xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    *out = s_outbox;
    xSemaphoreGive(s_chat_lock);
}

uint32_t cc1101_chat_rx_count(void) { return s_chat_rx_count; }

void cc1101_chat_tx_stats(uint32_t *frames, int *last_err, uint8_t *last_marc)
{
    if (frames) *frames = s_chat_tx_frames;
    if (last_err) *last_err = s_chat_tx_last_err;
    if (last_marc) *last_marc = s_chat_tx_last_marc;
}

/* ---------------- 接收任务 ---------------- */
static void rx_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!s_present || !s_rx_on) continue;
        chat_engine_step();
    }
}

/* ---------------- 对外接口 ---------------- */
esp_err_t cc1101_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_chat_lock = xSemaphoreCreateMutex();

    /* 从 NVS 恢复射频设置与名字 */
    nvs_handle_t nv;
    if (nvs_open("cc1101", NVS_READONLY, &nv) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(nv, "freq_khz", &v) == ESP_OK && v >= 300000 && v <= 928000) s_freq = v / 1000.0f;
        if (nvs_get_i32(nv, "power", &v) == ESP_OK && v >= -30 && v <= 12) s_power = v;
        size_t nlen = sizeof(s_chat_name);
        if (nvs_get_str(nv, "chatname", s_chat_name, &nlen) != ESP_OK || nlen <= 1) strcpy(s_chat_name, "ESP32C3");
        nvs_close(nv);
    }

    gpio_config_t cs = { .pin_bit_mask = 1ULL << PIN_CS, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&cs);
    gpio_set_level(PIN_CS, 1);
    gpio_config_t gdo = { .pin_bit_mask = 1ULL << PIN_GDO0, .mode = GPIO_MODE_INPUT };
    gpio_config(&gdo);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI, .miso_io_num = PIN_MISO, .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) { ESP_LOGE(TAG, "spi bus init failed: %s", esp_err_to_name(err)); return err; }
    spi_device_interface_config_t dev = {
        .mode = 0, .clock_speed_hz = 4000000, .spics_io_num = -1, .queue_size = 1,
    };
    err = spi_bus_add_device(SPI2_HOST, &dev, &s_spi);
    if (err != ESP_OK) { ESP_LOGE(TAG, "spi add device failed: %s", esp_err_to_name(err)); return err; }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    chip_reset();
    s_partnum = rd_status(S_PARTNUM);
    s_version = rd_status(S_VERSION);
    /* 真芯片: PARTNUM=0x00, VERSION=0x14 (少数批次 0x04/0x24); 没接模块时 MISO 悬空读回 0xFF */
    s_present = !(s_partnum == 0xFF && s_version == 0xFF) && s_version != 0x00;
    if (s_present) {
        config_chat_regs();
        enter_rx();
        ESP_LOGI(TAG, "CC1101 found: partnum=0x%02X version=0x%02X, %.2f MHz, 2-FSK 2.4kbps, %d dBm, "
                 "chat mode (SubG-Chat compatible, name=%s), RX on",
                 s_partnum, s_version, s_freq, s_power, s_chat_name);
    } else {
        ESP_LOGW(TAG, "CC1101 not detected (partnum=0x%02X version=0x%02X), RF disabled",
                 s_partnum, s_version);
    }
    xSemaphoreGive(s_lock);

    xTaskCreate(rx_task, "cc_chat", 4096, NULL, 4, NULL);
    return ESP_OK;
}

bool cc1101_present(void) { return s_present; }

static void save_settings(void)
{
    nvs_handle_t nv;
    if (nvs_open("cc1101", NVS_READWRITE, &nv) != ESP_OK) return;
    nvs_set_i32(nv, "freq_khz", (int32_t)(s_freq * 1000));
    nvs_set_i32(nv, "power", s_power);
    nvs_commit(nv);
    nvs_close(nv);
}

int cc1101_dump_regs(uint8_t regs[0x2F], uint8_t status[4])
{
    if (!s_present) return -1;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i <= 0x2E; i++) regs[i] = rd_reg((uint8_t)i);
    status[0] = rd_status(S_MARCSTATE);
    status[1] = rd_status(S_RSSI);
    status[2] = rd_status(S_RXBYTES);
    status[3] = rd_status(0x38);  /* PKTSTATUS */
    xSemaphoreGive(s_lock);
    return 0;
}

void cc1101_get_info(cc1101_info_t *out)
{
    memset(out, 0, sizeof(*out));
    out->present = s_present;
    out->partnum = s_partnum;
    out->version = s_version;
    out->freq_mhz = s_freq;
    out->power_dbm = s_power;
    out->rx_on = s_rx_on;
    if (s_present) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        out->rssi_dbm = rssi_convert(rd_status(S_RSSI));
        out->marcstate = rd_status(S_MARCSTATE) & 0x1F;
        xSemaphoreGive(s_lock);
    }
}

static bool freq_valid(float m)
{
    return (m >= 300 && m <= 348) || (m >= 387 && m <= 464) || (m >= 779 && m <= 928);
}

esp_err_t cc1101_set_freq(float mhz)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (!freq_valid(mhz)) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strobe(ST_SIDLE);
    s_freq = mhz;
    apply_freq();
    chat_fix_tail_regs();   /* calibrate 可能改 TEST0, 兜底重写 */
    if (s_rx_on) enter_rx();
    xSemaphoreGive(s_lock);
    save_settings();
    return ESP_OK;
}

esp_err_t cc1101_set_power(int dbm)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (dbm < -30 || dbm > 12) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_power = dbm;
    apply_pa();
    xSemaphoreGive(s_lock);
    save_settings();
    return ESP_OK;
}

void cc1101_set_rx(bool on)
{
    s_rx_on = on;
    if (!s_present) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (on) enter_rx(); else strobe(ST_SIDLE);
    xSemaphoreGive(s_lock);
}