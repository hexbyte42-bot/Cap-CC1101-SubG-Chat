#pragma once
/* CC1101 433MHz 模块驱动 (ESP-IDF / SPI) —— 仅聊天模式 (SubG-Chat).
 * 与 CardputerZero 的 Cap-CC1101-SubG-Chat 应用双向互通.
 * 接线: SCK=GPIO5, MOSI/SI=GPIO6, MISO/SO=GPIO7, CSN=GPIO10, GDO0=GPIO3.
 *
 * 射频 (与 Zero 端应用逐项对齐): 2-FSK, 2.4kbps, 频偏 25.4kHz,
 * RX 带宽约 203kHz (放宽以覆盖两机晶振相对频偏), 同步字 0x12AD 16/16,
 * 前导 4 字节, 变长包 + CRC + 附加状态字节 (RSSI/LQI), 无地址过滤.
 *
 * 帧协议 (读自 Zero 端源码 src/radio/chat_protocol.cpp):
 *   数据帧: C3 D1 + token(3B 大端, 24 位非零) + 载荷(<=56B);
 *   载荷可带发送者名块: [0x80|名长][名字<=10B][正文];
 *   应答帧: C3 A1 + token(3B).
 * 接收方对每个数据帧 (含重复帧) 在 240ms 后回 ACK, 按 token 去重 (最近 64 个);
 * 发送方等 ACK 1800ms, 最多 5 次, 次间退避 80-200ms.
 * 无魔数的老式裸帧也收下 (标记 legacy, 不回 ACK).
 * 频率须与 Zero 端应用里选的预设一致 (433 模块用 433.92MHz).
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define CC1101_MAX_PAYLOAD   61  /* 64 字节 FIFO 留长度字节与余量 */
#define CC1101_CHAT_MAX_TEXT 56
#define CC1101_CHAT_NAME_MAX 10
#define CC1101_CHAT_INBOX    16

typedef struct {
    bool    present;
    uint8_t partnum;     /* 期望 0x00 */
    uint8_t version;     /* 期望 0x14 */
    float   freq_mhz;
    int     power_dbm;
    int     rssi_dbm;    /* 当前 RSSI (RX 时有效) */
    uint8_t marcstate;   /* 0x0D=RX, 0x01=IDLE ... */
    bool    rx_on;
} cc1101_info_t;

/* 初始化 SPI + 芯片并按聊天模式配置; 检测不到模块也返回 ESP_OK (present=false) */
esp_err_t cc1101_init(void);
bool cc1101_present(void);
void cc1101_get_info(cc1101_info_t *out);
/* 只读转储: 配置寄存器 0x00..0x2E + 状态 [MARCSTATE, RSSI, RXBYTES, PKTSTATUS]; -1=无模块 */
int cc1101_dump_regs(uint8_t regs[0x2F], uint8_t status[4]);

/* freq 范围: 300-348 / 387-464 / 779-928 MHz (模块是 433 的, 跨频段严重失配,
 * 实际只建议 387-464 内调, 与 Zero 端两边都选 433.92MHz 预设) */
esp_err_t cc1101_set_freq(float mhz);   /* 存 NVS */
esp_err_t cc1101_set_power(int dbm);    /* -30 .. +12, 按频段 PA 表取档, 存 NVS */
void cc1101_set_rx(bool on);            /* true=进 RX 监听, false=IDLE */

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
/* 发射统计: frames=实际发完的帧数; last_err: 0 正常, 1 未启动(TX 没开始),
 * 2 未完成, 3 TXFIFO 下溢; last_marc=最近一次发射后的 MARCSTATE */
void cc1101_chat_tx_stats(uint32_t *frames, int *last_err, uint8_t *last_marc);