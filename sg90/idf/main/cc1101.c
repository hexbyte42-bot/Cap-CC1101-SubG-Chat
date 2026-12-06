/* CC1101 驱动 (ESP-IDF 原生 SPI). 寄存器配置与 PA 表取自 SmartRC-CC1101 驱动
 * (LSatan, 基于 ELECHOUSE CC1101 库) 的包模式 (ccmode=1) 配置, 频率公式同该库 v3.
 * SPI 事务格式与上电复位时序参考 ryan2625/ESP32-CC1101 (ESP-IDF 指南) 与 TI 数据手册 19.1 节.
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
#include "freertos/queue.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs.h"

static const char *TAG = "cc1101";

/* 接线 (避开 USB 18/19, UART 20/21, BOOT 9, 启动绑带 2/8, LED/Flash 12/13, 舵机 4) */
#define PIN_SCK   5
#define PIN_MOSI  6
#define PIN_MISO  7
#define PIN_CS    10
#define PIN_GDO0  3
#define PIN_GDO2  1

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
static int s_mod = 1; /* GFSK */
static bool s_rx_on = true;
static cc1101_packet_t s_last;
static volatile bool s_have_packet;
static volatile uint32_t s_rx_count;

/* 遥控模式状态 */
static int s_rfmode = CC_MODE_PACKET;
static QueueHandle_t s_edge_q;
static cc1101_capture_t s_cap;
static volatile bool s_have_cap;
static volatile uint32_t s_cap_count;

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

static void apply_pa_ex(bool ask);
static void apply_pa(void) { apply_pa_ex(s_rfmode == CC_MODE_REMOTE || (s_rfmode == CC_MODE_PACKET && s_mod == 2)); }
static void apply_pa_ex(bool ask)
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
    if (ask) { pat[0] = 0; pat[1] = tab[idx]; }  /* ASK/OOK: [0]=关断电平, [1]=发射电平 */
    else     { pat[0] = tab[idx]; pat[1] = 0; }
    wr_burst(R_PATABLE, pat, 8);
}

/* SmartRC Calibrate(): 按频段写 FSCTRL0 校准偏移与 TEST0 */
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
    float thr = (band == 0) ? 322.88f : (band == 1) ? 430.5f : (band == 2) ? 861.0f : 1e9f;
    if (band != 3 && s_freq < thr) {
        wr_reg(R_TEST0, 0x0B);
    } else {
        wr_reg(R_TEST0, 0x09);
        int s = rd_status(R_FSCAL2);
        if (s < 32) wr_reg(R_FSCAL2, (uint8_t)(s + 32));
    }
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

static void apply_modulation(void)
{
    static const uint8_t fmt[5] = {0x00, 0x10, 0x30, 0x40, 0x70}; /* 2FSK GFSK ASK 4FSK MSK */
    uint8_t cur = rd_reg(R_MDMCFG2) & ~0x70;
    wr_reg(R_MDMCFG2, cur | fmt[s_mod]);
    wr_reg(R_FREND0, s_mod == 2 ? 0x11 : 0x10);
    apply_pa();
}

static void config_regs(void)
{
    wr_reg(R_FSCTRL1, 0x06);
    wr_reg(R_FSCTRL0, 0x00);
    apply_freq();
    wr_reg(R_SYNC1, 0xD3);
    wr_reg(R_SYNC0, 0x91);
    wr_reg(R_MDMCFG4, 0x8B);  /* RX 带宽约 203kHz, DRATE_E=11 */
    wr_reg(R_MDMCFG3, 0xF8);  /* DRATE_M -> 约 100kBaud */
    wr_reg(R_MDMCFG2, 0x12);  /* DC 滤波开, GFSK, 无曼彻斯特, 同步模式 16/16 */
    wr_reg(R_MDMCFG1, 0x02);  /* 前导 2 字节 */
    wr_reg(R_MDMCFG0, 0xF8);
    wr_reg(R_CHANNR, 0x00);
    wr_reg(R_DEVIATN, 0x47);
    wr_reg(R_FREND1, 0x56);
    wr_reg(R_MCSM0, 0x18);    /* 离开 RX/TX 时自动校准 */
    wr_reg(R_FOCCFG, 0x16);
    wr_reg(R_BSCFG, 0x1C);
    wr_reg(R_AGCCTRL2, 0xC7);
    wr_reg(R_AGCCTRL1, 0x00);
    wr_reg(R_AGCCTRL0, 0xB2);
    wr_reg(R_FSCAL3, 0xE9);
    wr_reg(R_FSCAL2, 0x2A);
    wr_reg(R_FSCAL1, 0x00);
    wr_reg(R_FSCAL0, 0x1F);
    wr_reg(R_FSTEST, 0x59);
    wr_reg(R_TEST2, 0x81);
    wr_reg(R_TEST1, 0x35);
    wr_reg(R_TEST0, 0x09);
    wr_reg(R_PKTCTRL1, 0x04); /* 附加状态字节 (RSSI/LQI), 无地址过滤 */
    wr_reg(R_PKTCTRL0, 0x05); /* 普通 FIFO 模式, CRC 开, 可变长包 */
    wr_reg(R_ADDR, 0x00);
    wr_reg(R_PKTLEN, CC1101_MAX_PAYLOAD);
    wr_reg(R_IOCFG0, 0x06);   /* GDO0: 同步字锁定到整包结束 */
    wr_reg(R_IOCFG2, 0x0B);
    apply_modulation();
    apply_pa();
}

static void enter_rx(void)
{
    /* FIX: chat 模式重_apply 尾部寄存器, 防被 packet 配置/calibrate 撕碎.
     * 实测芯片曾混入 packet 值: TEST2/1/0=0x81/0x35/0x09, PKTCTRL1=0x04,
     * IOCFG2=0x0B, FSCAL1=0x19 -> 有载波(RSSI -84)但无 SFD/sync, rxbytes=0. */
    if (s_rfmode == CC_MODE_CHAT) {
        wr_reg(R_TEST2, 0x88);
        wr_reg(R_TEST1, 0x31);
        wr_reg(R_TEST0, 0x0B);
        wr_reg(R_PKTCTRL1, 0x64);
        wr_reg(R_IOCFG2, 0x2E);
        wr_reg(R_FSCAL1, 0x00);
    }
    strobe(ST_SIDLE);
    strobe(ST_SFRX);
    strobe(ST_SRX);
}

/* 上电复位 (数据手册 19.1 / SmartRC Reset 时序) */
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

/* ================= 聊天模式 (与 Cap-CC1101-SubG-Chat 互通) =================
 * 寄存器配置照该应用在 433.92MHz 预设下的实际配置 (其通用配置路径):
 * 2-FSK, 2.4kbps (MDMCFG4=0xF6/MDMCFG3=0x83), 频偏 25.4kHz (DEVIATN=0x40),
 * RX 带宽 58kHz, 同步字 0x12AD 16/16, 前导 2 字节, PQT=3, 变长包 + CRC + 状态字节.
 * 433 频段 PA 表与该应用一致 (其表 433 列与 SmartRC 433 表相同), 沿用 apply_pa.
 */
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

static void config_chat_regs(void)
{
    wr_reg(R_FSCTRL1, 0x0C);  /* 与对端通用路径一致 (POR 值, 其代码不改此项) */
    wr_reg(R_FSCTRL0, 0x00);
    apply_freq();
    wr_reg(R_SYNC1, 0x12);
    wr_reg(R_SYNC0, 0xAD);
    /* FIX v2 (间歇丢同步): BW 58k->FOC±14.5k / 102k->±25k 仍边际 (实测 102k 0/10, 203k 6/10 crc_ok).
     * 放宽到 ~203kHz (FOC±50k) 覆盖晶振相对差 ~15.3kHz 并留裕量. DRATE_E=6 保持 2.4kBaud. */
    wr_reg(R_MDMCFG4, 0x86);  /* BW ~203kHz + DRATE_E=6 */
    wr_reg(R_MDMCFG3, 0x83);  /* DRATE_M -> 2.4kbps */
    wr_reg(R_MDMCFG2, 0x02);  /* 2-FSK, 同步 16/16 */
    /* FIX v2: 前导 2->4 字节, 给对端 FOC/位同步更多收敛时间, 降低间歇丢同步.
     * 需与 Zero 侧 preamble_bits=32 同步修改 (双方前导一致). */
    wr_reg(R_MDMCFG1, 0x20);  /* 前导 4 字节 */
    wr_reg(R_MDMCFG0, 0xF8);
    wr_reg(R_CHANNR, 0x00);
    wr_reg(R_DEVIATN, 0x40);  /* 25.4kHz */
    wr_reg(R_FREND1, 0x56);
    wr_reg(R_FREND0, 0x10);
    wr_reg(R_MCSM2, 0x07);
    /* FIX (接收几乎全败的真因): 0x0C 的 RXOFF_MODE=0(IDLE), 每收完一包电台回 IDLE;
     * 而 rx_task 读 FIFO 前要求 MARC==RX, 否则 enter_rx() 把刚收的包丢弃.
     * 注释"RX 后保持 RX"与代码不符. 改 RXOFF=RX(3), TXOFF=RX(3) => 0x3C. */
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
    wr_reg(R_TEST2, 0x88);
    wr_reg(R_TEST1, 0x31);
    wr_reg(R_TEST0, 0x0B);
    wr_reg(R_PKTCTRL1, 0x64); /* PQT=3 + 附加状态字节, 无地址过滤 */
    wr_reg(R_PKTCTRL0, 0x05); /* 变长包 + CRC */
    wr_reg(R_ADDR, 0x00);
    wr_reg(R_PKTLEN, CC1101_MAX_PAYLOAD);
    wr_reg(R_IOCFG0, 0x06);
    wr_reg(R_IOCFG2, 0x2E);
    apply_pa_ex(false);       /* 2-FSK 用 FSK 布局 (不能是 ASK 的 [0]=关断) */
    /* FIX: 尾部寄存器再写一遍, 防同函数内 apply_freq/calibrate 等把 TEST0 等改回 packet 值 */
    wr_reg(R_TEST2, 0x88);
    wr_reg(R_TEST1, 0x31);
    wr_reg(R_TEST0, 0x0B);
    wr_reg(R_PKTCTRL1, 0x64);
    wr_reg(R_FSCAL1, 0x00);
}

/* 聊天帧发送 (内部版, 不查模式): 发完按 s_rx_on 回 RX.
 * 之前是 void: GDO0 超时 (射频根本没启动/没发完) 会被静默吞掉, 空口没东西、
 * 串口也没日志, 正是 "发射没有任何东西" 时最难定位的一环. 现在返回错误并记日志. */
static esp_err_t chat_tx_frame(const uint8_t *data, int len)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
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
    if (s_rx_on) enter_rx();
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

/* 尝试从 RX FIFO 读出一整包 (含 2 字节状态); 无完整包返回 false. 内部自管 s_lock */
static bool chat_fifo_read(uint8_t *buf, int *out_len, uint8_t status[2])
{
    bool got = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if ((rd_status(S_MARCSTATE) & 0x1F) != MARC_RX) { enter_rx(); xSemaphoreGive(s_lock); return false; }
    uint8_t rxb = rd_status(S_RXBYTES);
    if (rxb & 0x80) { strobe(ST_SFRX); strobe(ST_SRX); xSemaphoreGive(s_lock); return false; }
    uint8_t n = rxb & 0x7F;
    if (n > 0 && gpio_get_level(PIN_GDO0) == 0) {  /* GDO0 低 = 整包已收完 */
        uint8_t len = rd_reg(R_FIFO);
        if (len >= 1 && len <= CC1101_MAX_PAYLOAD && n >= (uint8_t)(1 + len + 2)) {
            rd_burst(R_FIFO, buf, len);
            rd_burst(R_FIFO, status, 2);
            *out_len = len;
            got = true;
        }
        strobe(ST_SFRX);
        strobe(ST_SRX);
    }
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
    if (!(lqi_byte & 0x80)) return;  /* CRC 错, 对端同样丢弃 */
    int lqi = lqi_byte & 0x7F;
    if (len >= 2 && data[0] == 0xC3 && data[1] == 0xA1) {  /* ACK 帧 */
        if (len == 5 && in_send) {
            uint32_t tok = ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 8) | data[4];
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
        /* 对端在发完后 240ms 才回 ACK 是为了让发送方切回 RX; 我方照做 */
        vTaskDelay(pdMS_TO_TICKS(240));
        uint8_t ack[5] = {0xC3, 0xA1, (uint8_t)(tok >> 16), (uint8_t)(tok >> 8), (uint8_t)tok};
        chat_tx_frame(ack, 5);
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
        while (!acked && esp_timer_get_time() < deadline) {
            uint8_t buf[CC1101_MAX_PAYLOAD], st[2];
            int len = 0;
            if (chat_fifo_read(buf, &len, st)) {
                chat_process_frame(buf, len, rssi_convert(st[0]), st[1], true, tok, &acked);
            } else {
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

/* rx_task 在聊天模式下每轮调用: 先处理排队发送, 否则收一帧 */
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
    if (s_rfmode != CC_MODE_CHAT) return ESP_ERR_INVALID_STATE;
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
    uint8_t payload[CC1101_MAX_PAYLOAD];
    uint8_t status[2];
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (!s_present) continue;
        if (s_rfmode == CC_MODE_CHAT) { if (s_rx_on) chat_engine_step(); continue; }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (!s_rx_on || s_rfmode != CC_MODE_PACKET) { xSemaphoreGive(s_lock); continue; }
        uint8_t marc = rd_status(S_MARCSTATE) & 0x1F;
        if (marc != MARC_RX) { enter_rx(); xSemaphoreGive(s_lock); continue; }
        uint8_t rxb = rd_status(S_RXBYTES);
        if (rxb & 0x80) { /* RX FIFO 溢出 */
            strobe(ST_SFRX); strobe(ST_SRX);
            xSemaphoreGive(s_lock); continue;
        }
        uint8_t n = rxb & 0x7F;
        if (n == 0) { xSemaphoreGive(s_lock); continue; }
        /* GDO0 在收包期间为高, 整包收完才拉低; 此时 FIFO 里才是完整一包,
         * 否则读掉长度字节会把 FIFO 读乱 */
        if (gpio_get_level(PIN_GDO0) != 0) { xSemaphoreGive(s_lock); continue; }
        /* 可变长包: 首字节=长度, 其后 len 字节载荷 + 2 字节状态 */
        uint8_t len = rd_reg(R_FIFO);
        if (len == 0 || len > CC1101_MAX_PAYLOAD) {
            strobe(ST_SFRX); strobe(ST_SRX);
            xSemaphoreGive(s_lock); continue;
        }
        if (n < (uint8_t)(1 + len + 2)) { xSemaphoreGive(s_lock); continue; } /* 还没收完 */
        rd_burst(R_FIFO, payload, len);
        rd_burst(R_FIFO, status, 2);
        s_last.len = len;
        memcpy(s_last.data, payload, len);
        s_last.rssi_dbm = rssi_convert(status[0]);
        s_last.lqi = status[1] & 0x7F;
        s_last.crc_ok = (status[1] & 0x80) != 0;
        s_last.ts_ms = (uint32_t)(esp_timer_get_time() / 1000);
        s_last.count = ++s_rx_count;
        s_have_packet = true;
        ESP_LOGI(TAG, "RX %u bytes rssi=%d lqi=%u crc=%d", len, s_last.rssi_dbm, s_last.lqi, s_last.crc_ok);
        strobe(ST_SFRX);
        strobe(ST_SRX);
        xSemaphoreGive(s_lock);
    }
}

/* ---------------- 对外接口 ---------------- */
static void cap_task(void *arg);

esp_err_t cc1101_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_chat_lock = xSemaphoreCreateMutex();

    /* 从 NVS 恢复射频设置 (main 已开自己的句柄; 这里单独开一个命名空间) */
    nvs_handle_t nv;
    if (nvs_open("cc1101", NVS_READONLY, &nv) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(nv, "freq_khz", &v) == ESP_OK && v >= 300000 && v <= 928000) s_freq = v / 1000.0f;
        if (nvs_get_i32(nv, "power", &v) == ESP_OK && v >= -30 && v <= 12) s_power = v;
        if (nvs_get_i32(nv, "mod", &v) == ESP_OK && v >= 0 && v <= 4) s_mod = v;
        if (nvs_get_i32(nv, "mode", &v) == ESP_OK && v >= 0 && v <= 2) s_rfmode = v;
        size_t nlen = sizeof(s_chat_name);
        if (nvs_get_str(nv, "chatname", s_chat_name, &nlen) != ESP_OK || nlen <= 1) strcpy(s_chat_name, "ESP32C3");
        nvs_close(nv);
    }

    gpio_config_t cs = { .pin_bit_mask = 1ULL << PIN_CS, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&cs);
    gpio_set_level(PIN_CS, 1);
    gpio_config_t gdo = { .pin_bit_mask = (1ULL << PIN_GDO0) | (1ULL << PIN_GDO2), .mode = GPIO_MODE_INPUT };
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
        config_regs();
        enter_rx();
        ESP_LOGI(TAG, "CC1101 found: partnum=0x%02X version=0x%02X, %.2f MHz, %s, %d dBm, RX on",
                 s_partnum, s_version, s_freq, cc1101_mod_name(s_mod), s_power);
    } else {
        ESP_LOGW(TAG, "CC1101 not detected (partnum=0x%02X version=0x%02X), RF disabled",
                 s_partnum, s_version);
    }
    xSemaphoreGive(s_lock);

    xTaskCreate(rx_task, "cc_rx", 3072, NULL, 4, NULL);
    s_edge_q = xQueueCreate(1024, sizeof(uint32_t));
    xTaskCreate(cap_task, "cc_cap", 4096, NULL, 6, NULL);
    gpio_install_isr_service(0);
    if (s_present && s_rfmode != CC_MODE_PACKET) cc1101_set_mode(s_rfmode);
    return ESP_OK;
}

bool cc1101_present(void) { return s_present; }

static void save_settings(void)
{
    nvs_handle_t nv;
    if (nvs_open("cc1101", NVS_READWRITE, &nv) != ESP_OK) return;
    nvs_set_i32(nv, "freq_khz", (int32_t)(s_freq * 1000));
    nvs_set_i32(nv, "power", s_power);
    nvs_set_i32(nv, "mod", s_mod);
    nvs_set_i32(nv, "mode", s_rfmode);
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
    out->modulation = (s_rfmode == CC_MODE_CHAT) ? 0 : s_mod;  /* 聊天模式实际调制固定 2-FSK */
    out->rx_on = s_rx_on;
    out->rf_mode = s_rfmode;
    out->remote_count = s_cap_count;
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

esp_err_t cc1101_set_modulation(int mod)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (s_rfmode == CC_MODE_CHAT) return mod == 0 ? ESP_OK : ESP_ERR_INVALID_STATE; /* 聊天模式固定 2-FSK, 选 2-FSK 视为无操作 */
    if (mod < 0 || mod > 4) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strobe(ST_SIDLE);
    s_mod = mod;
    apply_modulation();
    if (s_rx_on) enter_rx();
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

esp_err_t cc1101_send(const uint8_t *data, uint8_t len)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (s_rfmode != CC_MODE_PACKET) return ESP_ERR_INVALID_STATE; /* 遥控模式下先切回数据包模式 */
    if (len == 0 || len > CC1101_MAX_PAYLOAD) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strobe(ST_SIDLE);
    strobe(ST_SFTX);
    wr_reg(R_FIFO, len);            /* 可变长模式: 首字节写长度 */
    wr_burst(R_FIFO, data, len);
    strobe(ST_STX);
    /* 等 GDO0 拉高 (同步字发出) 再拉低 (整包发完), 各 500ms 超时 */
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_GDO0) == 0 && (esp_timer_get_time() - t0) / 1000 < 500) vTaskDelay(1);
    t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_GDO0) != 0 && (esp_timer_get_time() - t0) / 1000 < 500) vTaskDelay(1);
    strobe(ST_SFTX);
    esp_err_t err = ESP_OK;
    if ((rd_status(S_MARCSTATE) & 0x1F) == 0x16) err = ESP_FAIL; /* TXFIFO_UNDERFLOW */
    if (s_rx_on) enter_rx();
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "TX %u bytes -> %s", len, esp_err_to_name(err));
    return err;
}

bool cc1101_last_packet(cc1101_packet_t *out, bool clear)
{
    if (!s_have_packet) return false;
    memcpy(out, &s_last, sizeof(*out));
    if (clear) s_have_packet = false;
    return true;
}

uint32_t cc1101_rx_count(void) { return s_rx_count; }

const char *cc1101_mod_name(int mod)
{
    static const char *names[5] = {"2-FSK", "GFSK", "ASK/OOK", "4-FSK", "MSK"};
    return (mod >= 0 && mod <= 4) ? names[mod] : "?";
}

/* ================= 遥控模式 (OOK 学码/重放) ================= */
static void config_remote_regs(void)
{
    wr_reg(R_FSCTRL1, 0x06);
    wr_reg(R_FSCTRL0, 0x00);
    apply_freq();
    wr_reg(R_MDMCFG4, 0x87);  /* RX 带宽约 203kHz, DRATE_E=7 -> 异步速率约 5kBaud */
    wr_reg(R_MDMCFG3, 0x93);
    wr_reg(R_MDMCFG2, 0x30);  /* ASK/OOK, DC 滤波开, 无同步字 (异步串行不用) */
    wr_reg(R_MDMCFG1, 0x02);
    wr_reg(R_MDMCFG0, 0xF8);
    wr_reg(R_CHANNR, 0x00);
    wr_reg(R_DEVIATN, 0x47);
    wr_reg(R_FREND1, 0x56);
    wr_reg(R_FREND0, 0x11);   /* ASK */
    wr_reg(R_MCSM0, 0x18);
    wr_reg(R_FOCCFG, 0x16);
    wr_reg(R_BSCFG, 0x1C);
    wr_reg(R_AGCCTRL2, 0xC7);
    wr_reg(R_AGCCTRL1, 0x00);
    wr_reg(R_AGCCTRL0, 0xB2);
    wr_reg(R_FSCAL3, 0xE9);
    wr_reg(R_FSCAL2, 0x2A);
    wr_reg(R_FSCAL1, 0x00);
    wr_reg(R_FSCAL0, 0x1F);
    wr_reg(R_FSTEST, 0x59);
    wr_reg(R_TEST2, 0x81);
    wr_reg(R_TEST1, 0x35);
    wr_reg(R_TEST0, 0x09);
    wr_reg(R_PKTCTRL1, 0x04);
    wr_reg(R_PKTCTRL0, 0x32); /* 异步串行模式 (PKT_FORMAT=3), 无限长 */
    wr_reg(R_ADDR, 0x00);
    wr_reg(R_PKTLEN, 0x00);
    wr_reg(R_IOCFG2, 0x0D);
    wr_reg(R_IOCFG0, 0x0D);   /* GDO0: RX=串行数据输出, TX=串行数据输入 */
    apply_pa();
}

static void IRAM_ATTR gdo_isr(void *arg)
{
    uint32_t ts = (uint32_t)esp_timer_get_time();
    if (s_edge_q) xQueueSendFromISR(s_edge_q, &ts, NULL);
}

/* RCSwitch 协议 1 解码 (EV1527/PT2262 家族): 同步=高1:低31, 0=1:3, 1=3:1 */
static bool decode_protocol1(cc1101_capture_t *c)
{
    for (int i = 1; i + 2 < c->edges; i += 2) {  /* 奇数下标是低电平段 */
        uint32_t low = c->dur_us[i];
        if (low < 6000 || low > 45000) continue;
        int base = (int)(low / 31);
        if (base < 80 || base > 1500) continue;
        uint32_t code = 0;
        int bits = 0;
        for (int j = i + 1; j + 1 < c->edges && bits < 32; j += 2) {
            float h = c->dur_us[j] / (float)base, l = c->dur_us[j + 1] / (float)base;
            if (l > 15) break;  /* 下一个同步 */
            int bit;
            if (h > 0.4f && h < 1.8f && l > 1.8f && l < 4.2f) bit = 0;
            else if (h > 1.8f && h < 4.2f && l > 0.4f && l < 1.8f) bit = 1;
            else break;
            code = (code << 1) | (uint32_t)bit;
            bits++;
        }
        if (bits >= 12) {
            c->decoded = true;
            c->code = code;
            c->bits = bits;
            c->bit_us = base;
            c->tristate[0] = 0;
            if (bits % 2 == 0) {  /* PT2262 三态: 00=0, 11=1, 01=F */
                bool ok = true;
                int t = 0;
                for (int k = 0; k < bits && t < 24; k += 2) {
                    int hi = (code >> (bits - 1 - k)) & 1, lo = (code >> (bits - 2 - k)) & 1;
                    if (hi == 0 && lo == 0) c->tristate[t++] = '0';
                    else if (hi == 1 && lo == 1) c->tristate[t++] = '1';
                    else if (hi == 0 && lo == 1) c->tristate[t++] = 'F';
                    else { ok = false; break; }
                }
                if (ok) c->tristate[t] = 0; else c->tristate[0] = 0;
            }
            return true;
        }
    }
    return false;
}

static void finalize_cap(const uint16_t *cur, int n)
{
    memset(&s_cap, 0, sizeof(s_cap));
    s_cap.available = true;
    s_cap.edges = (uint16_t)n;
    memcpy(s_cap.dur_us, cur, n * sizeof(uint16_t));
    s_cap.ts_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_cap.count = ++s_cap_count;
    decode_protocol1(&s_cap);
    s_have_cap = true;
    ESP_LOGI(TAG, "remote capture #%lu: %d edges decoded=%d code=0x%lX bits=%d base=%dus",
             (unsigned long)s_cap.count, n, s_cap.decoded,
             (unsigned long)s_cap.code, s_cap.bits, s_cap.bit_us);
}

static void cap_task(void *arg)
{
    static uint16_t cur[CC1101_CAP_MAX];
    int n = 0;
    uint32_t last_ts = 0;
    int last_level = 1;
    bool have_start = false;
    while (1) {
        uint32_t ts;
        if (xQueueReceive(s_edge_q, &ts, pdMS_TO_TICKS(15)) == pdTRUE) {
            if (s_rfmode != CC_MODE_REMOTE) { n = 0; have_start = false; continue; }
            int lvl = gpio_get_level(PIN_GDO0);  /* 边沿之后的新电平 */
            if (!have_start) { have_start = true; last_ts = ts; last_level = lvl; continue; }
            uint32_t dur = ts - last_ts;
            last_ts = ts;
            int seg_level = last_level;
            last_level = lvl;
            if (dur > 10000) {  /* 帧间隔: 一帧结束 */
                if (n >= 12) finalize_cap(cur, n);
                n = 0;
                have_start = false;
                continue;
            }
            if (dur > 0 && n < CC1101_CAP_MAX) {
                if (n == 0 && seg_level == 0) continue;  /* 时序必须从高电平段开始 */
                cur[n++] = dur > 65535 ? 65535 : (uint16_t)dur;
            }
        } else if (have_start && (uint32_t)esp_timer_get_time() - last_ts > 10000) {
            if (n >= 12) finalize_cap(cur, n);
            n = 0;
            have_start = false;
        }
    }
}

int cc1101_get_mode(void) { return s_rfmode; }

esp_err_t cc1101_set_mode(int mode)
{
    if (mode != CC_MODE_PACKET && mode != CC_MODE_REMOTE && mode != CC_MODE_CHAT) return ESP_ERR_INVALID_ARG;
    if (!s_present) { s_rfmode = mode; return ESP_ERR_INVALID_STATE; }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    strobe(ST_SIDLE);
    s_rfmode = mode;
    if (mode == CC_MODE_PACKET) {
        gpio_isr_handler_remove(PIN_GDO0);
        gpio_set_intr_type(PIN_GDO0, GPIO_INTR_DISABLE);
        gpio_set_direction(PIN_GDO0, GPIO_MODE_INPUT);
        config_regs();
        if (s_rx_on) enter_rx();
    } else if (mode == CC_MODE_CHAT) {
        gpio_isr_handler_remove(PIN_GDO0);
        gpio_set_intr_type(PIN_GDO0, GPIO_INTR_DISABLE);
        gpio_set_direction(PIN_GDO0, GPIO_MODE_INPUT);
        config_chat_regs();
        if (s_rx_on) enter_rx();
        ESP_LOGI(TAG, "rf mode -> chat (SubG-Chat compatible, name=%s)", s_chat_name);
    } else {
        config_remote_regs();
        gpio_set_direction(PIN_GDO0, GPIO_MODE_INPUT);
        gpio_set_intr_type(PIN_GDO0, GPIO_INTR_ANYEDGE);
        gpio_isr_handler_add(PIN_GDO0, gdo_isr, NULL);
        strobe(ST_SRX);
    }
    xSemaphoreGive(s_lock);
    save_settings();
    ESP_LOGI(TAG, "rf mode -> %s", mode == CC_MODE_REMOTE ? "remote" : (mode == CC_MODE_CHAT ? "chat" : "packet"));
    return ESP_OK;
}

bool cc1101_remote_capture(cc1101_capture_t *out, bool clear)
{
    if (!s_have_cap) return false;
    memcpy(out, &s_cap, sizeof(*out));
    if (clear) s_have_cap = false;
    return true;
}

static void play_timings(const uint16_t *d, int n)
{
    int64_t next = esp_timer_get_time();
    for (int i = 0; i < n; i++) {
        gpio_set_level(PIN_GDO0, (i % 2 == 0) ? 1 : 0);
        next += d[i];
        int64_t remain;
        while ((remain = next - esp_timer_get_time()) > 0) {
            if (remain > 60) esp_rom_delay_us(50);
            else esp_rom_delay_us((uint32_t)remain);
        }
    }
    gpio_set_level(PIN_GDO0, 0);
}

esp_err_t cc1101_remote_send_timings(const uint16_t *dur_us, int n, int repeat)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    if (!dur_us || n < 2 || n > CC1101_CAP_MAX || repeat < 1 || repeat > 16) return ESP_ERR_INVALID_ARG;
    uint32_t total = 0;
    for (int i = 0; i < n; i++) total += dur_us[i];
    if (total == 0 || total * (uint32_t)repeat > 3000000) return ESP_ERR_INVALID_ARG; /* 总时长 <=3s */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool was_packet = (s_rfmode == CC_MODE_PACKET);
    gpio_set_intr_type(PIN_GDO0, GPIO_INTR_DISABLE);  /* 别把自己发的波形录回去 */
    strobe(ST_SIDLE);
    config_remote_regs();
    apply_pa_ex(true);
    gpio_set_direction(PIN_GDO0, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_GDO0, 0);
    strobe(ST_STX);
    esp_rom_delay_us(300);
    for (int r = 0; r < repeat; r++) play_timings(dur_us, n);
    gpio_set_level(PIN_GDO0, 0);
    strobe(ST_SIDLE);
    gpio_set_direction(PIN_GDO0, GPIO_MODE_INPUT);
    if (was_packet) {
        config_regs();
        if (s_rx_on) enter_rx();
    } else {
        config_remote_regs();
        if (s_edge_q) xQueueReset(s_edge_q);
        gpio_set_intr_type(PIN_GDO0, GPIO_INTR_ANYEDGE);
        strobe(ST_SRX);
    }
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "remote TX: %d edges x%d", n, repeat);
    return ESP_OK;
}

esp_err_t cc1101_remote_send_code(uint32_t code, int bits, int bit_us, int repeat)
{
    if (bits < 4 || bits > 32 || bit_us < 50 || bit_us > 2000) return ESP_ERR_INVALID_ARG;
    uint16_t d[2 + 32 * 2];
    int n = 0;
    d[n++] = (uint16_t)bit_us;
    d[n++] = (uint16_t)(31 * bit_us);
    for (int i = bits - 1; i >= 0; i--) {
        int b = (int)((code >> i) & 1);
        if (b) { d[n++] = (uint16_t)(3 * bit_us); d[n++] = (uint16_t)bit_us; }
        else   { d[n++] = (uint16_t)bit_us;       d[n++] = (uint16_t)(3 * bit_us); }
    }
    return cc1101_remote_send_timings(d, n, repeat);
}
