#pragma once
/* CC1101 433MHz 模块驱动 (ESP-IDF / SPI), 与 SG90 共存.
 * 接线: SCK=GPIO5, MOSI/SI=GPIO6, MISO/SO=GPIO7, CSN=GPIO10, GDO0=GPIO3, GDO2=GPIO1(可选)
 * 射频配置参考 SmartRC-CC1101 驱动的包模式 (可变长包 + CRC + 附加状态字节).
 * 默认: 433.92MHz, GFSK, 约100kBaud, 同步字 0xD391, 发射功率 +10dBm.
 */
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define CC1101_MAX_PAYLOAD 61

/* 工作模式: 数据包模式 (FIFO 包收发) / 遥控模式 (OOK 原始波形) / 聊天模式
 * (与 CardputerZero 的 Cap-CC1101-SubG-Chat 应用互通), 三者互斥, 寄存器配置不同 */
enum { CC_MODE_PACKET = 0, CC_MODE_REMOTE = 1, CC_MODE_CHAT = 2 };

typedef struct {
    bool    present;
    uint8_t partnum;     /* 期望 0x00 */
    uint8_t version;     /* 期望 0x14 */
    float   freq_mhz;
    int     power_dbm;
    int     modulation;  /* 0=2-FSK 1=GFSK 2=ASK/OOK 3=4-FSK 4=MSK */
    int     rssi_dbm;    /* 当前 RSSI (RX 时有效) */
    uint8_t marcstate;   /* 0x0D=RX, 0x01=IDLE ... */
    bool    rx_on;
    int     rf_mode;     /* CC_MODE_PACKET / CC_MODE_REMOTE */
    uint32_t remote_count; /* 累计捕获到的遥控帧数 */
} cc1101_info_t;

typedef struct {
    uint8_t  len;
    uint8_t  data[CC1101_MAX_PAYLOAD];
    int      rssi_dbm;
    uint8_t  lqi;
    bool     crc_ok;
    uint32_t ts_ms;      /* esp_timer 毫秒 */
    uint32_t count;      /* 累计收到包数 */
} cc1101_packet_t;

/* 初始化 SPI + 芯片; 检测不到模块也返回 ESP_OK (present=false), 不影响其他功能 */
esp_err_t cc1101_init(void);
bool cc1101_present(void);
void cc1101_get_info(cc1101_info_t *out);
/* 只读转储: 配置寄存器 0x00..0x2E + 状态 [MARCSTATE, RSSI, RXBYTES, PKTSTATUS]; -1=无模块 */
int cc1101_dump_regs(uint8_t regs[0x2F], uint8_t status[4]);

/* freq 范围: 300-348 / 387-464 / 779-928 MHz (模块是 433 的, 跨频段严重失配, 仅同频段内调) */
esp_err_t cc1101_set_freq(float mhz);
esp_err_t cc1101_set_power(int dbm);       /* -30 .. +12, 按频段 PA 表取档 */
esp_err_t cc1101_set_modulation(int mod);  /* 0..4 */
void cc1101_set_rx(bool on);               /* true=进 RX 监听, false=IDLE */

/* 同步发送一包 (载荷 <=61 字节), 发完自动回 RX */
esp_err_t cc1101_send(const uint8_t *data, uint8_t len);

/* 取最近收到的一包; clear=true 取后清除. 无新包返回 false */
bool cc1101_last_packet(cc1101_packet_t *out, bool clear);
uint32_t cc1101_rx_count(void);

const char *cc1101_mod_name(int mod);

/* ---------------- 遥控模式 (433 OOK 学码/重放) ----------------
 * 遥控模式下 CC1101 配置为 ASK/OOK 异步串行: 接收时 GDO0 输出解调后的原始波形,
 * GPIO 中断记录边沿时序; 发送时 GDO0 变成串行数据输入, 由 ESP 按时序驱动.
 * 解码支持 RCSwitch 协议 1 (EV1527/PT2262 家族: 同步 1:31, 0=1:3, 1=3:1).
 */
#define CC1101_CAP_MAX 1024

typedef struct {
    bool     available;
    uint16_t edges;                       /* 时序段数 (高/低交替, 从高电平开始) */
    uint16_t dur_us[CC1101_CAP_MAX];      /* 每段时长 us */
    bool     decoded;                     /* 是否解出协议 1 编码 */
    uint32_t code;                        /* 解出的码值 (MSB 先) */
    int      bits;                        /* 码长 bit 数 */
    int      bit_us;                      /* 估算的基准脉宽 us */
    char     tristate[25];                /* PT2262 三态表示 (0/1/F), 解不出为空串 */
    uint32_t ts_ms;
    uint32_t count;                       /* 累计捕获帧数 */
} cc1101_capture_t;

esp_err_t cc1101_set_mode(int mode);      /* CC_MODE_*, 存 NVS */
int cc1101_get_mode(void);

/* 取最近捕获的一帧遥控波形; clear=true 取后清除. 无捕获返回 false */
bool cc1101_remote_capture(cc1101_capture_t *out, bool clear);

/* 按原始时序重放 (dur_us 高/低交替, 从高开始), repeat 次; 任意模式可调用, 发完恢复原模式 */
esp_err_t cc1101_remote_send_timings(const uint16_t *dur_us, int n, int repeat);
/* 按协议 1 编码合成发送: code 码值, bits 码长, bit_us 基准脉宽, repeat 帧数 */
esp_err_t cc1101_remote_send_code(uint32_t code, int bits, int bit_us, int repeat);

/* ---------------- 聊天模式 (与 Cap-CC1101-SubG-Chat 互通) ----------------
 * 协议 (读自该应用源码): 2-FSK 2.4kbps, 频偏 25.4kHz, RX 带宽 58kHz,
 * 同步字 0x12AD, 前导 2 字节, 变长包 + CRC, 无地址过滤.
 * 数据帧: C3 D1 + token(3B 大端, 24 位非零) + 载荷(<=56B);
 * 载荷可带发送者名: [0x80|名长][名字<=10B][正文]; 应答帧: C3 A1 + token(3B).
 * 接收方对每个数据帧 (含重复帧) 在 240ms 后回 ACK; 发送方等 ACK 1800ms,
 * 最多 5 次, 次间退避 80-200ms; 接收方按 token 去重 (保留最近 64 个).
 * 频率须与 Zero 端应用里选的预设一致 (433 模块用 433.92MHz).
 */
#define CC1101_CHAT_MAX_TEXT 56
#define CC1101_CHAT_NAME_MAX 10
#define CC1101_CHAT_INBOX    16

enum { CC_CHAT_IDLE = 0, CC_CHAT_QUEUED = 1, CC_CHAT_SENDING = 2,
       CC_CHAT_ACKED = 3, CC_CHAT_FAILED = 4 };

typedef struct {
    bool     legacy;                          /* 无 C3 魔数的老式裸帧 */
    char     from[CC1101_CHAT_NAME_MAX + 1];  /* 发送者名, 无名为空串 */
    char     text[CC1101_CHAT_MAX_TEXT + 1];  /* 正文 (不可打印字节已替换为 '.') */
    uint32_t token;
    int      rssi_dbm;
    int      lqi;
    uint32_t age_ms;                          /* 取出时计算的距今毫秒 */
} cc1101_chat_msg_t;

typedef struct {
    int      state;                           /* CC_CHAT_* */
    uint32_t token;
    int      attempts;
    char     text[CC1101_CHAT_MAX_TEXT + 1];
} cc1101_chat_outbox_t;

esp_err_t cc1101_chat_set_name(const char *name);   /* 本机发送者名, 1-10 可打印 ASCII, 存 NVS */
void cc1101_chat_get_name(char *out, size_t len);
esp_err_t cc1101_chat_send(const char *text);       /* 排队发送 (异步, 后台带 ACK 重试) */
int cc1101_chat_inbox(cc1101_chat_msg_t *out, int max);  /* 按时间顺序拷出, 返回条数 */
void cc1101_chat_inbox_clear(void);
void cc1101_chat_outbox(cc1101_chat_outbox_t *out);
uint32_t cc1101_chat_rx_count(void);
/* 发射统计: frames=实际发完的帧数; last_err: 0 正常, 1 未启动(TX 没开始), 2 未完成, 3 TXFIFO 下溢; last_marc=最近一次发射后的 MARCSTATE */
void cc1101_chat_tx_stats(uint32_t *frames, int *last_err, uint8_t *last_marc);
