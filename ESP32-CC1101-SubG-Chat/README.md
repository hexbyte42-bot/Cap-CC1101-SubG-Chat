# ESP32-CC1101-SubG-Chat

ESP32-C3（合宙 CORE）+ CC1101 433MHz 模块的**纯聊天固件**：只做一件事——与
CardputerZero 上的 [Cap-CC1101-SubG-Chat](https://github.com/CardputerZero/Cap-CC1101-SubG-Chat)
应用通过 Sub-GHz 无线电双向发消息，浏览器网页控制。

由 `../sg90/idf` 剥离重写：去掉了 SG90 舵机、CC1101 数据包模式（裸 FIFO 收发）
和 433 遥控学码/重放模式，只保留聊天引擎与配网/Web/REST 框架。

## 功能

- 网页聊天：发消息、收件箱（最近 16 条）、发件状态（queued → sending → acked/failed）
- 与 Zero 端应用协议逐项对齐（见下文「协议」），自动 ACK、按 token 去重、超时重试
- 频率预设 315.000 / 433.920 / 868.000 / 915.000 MHz，功率 -30…10 dBm（存 NVS）
- 本机名字 1–10 可打印 ASCII（存 NVS，默认 `ESP32C3`），对方屏幕会显示
- 热点配网（captive portal）、mDNS `http://subg-chat.local`、REST JSON API（带 CORS）
- 消息只存内存，重启即失（与 Zero 端应用一致，仅当前会话）

## 接线（CC1101 → ESP32-C3）

| CC1101 | 接到 | 说明 |
|---|---|---|
| VCC | **3.3V** | 只能 3.3V，接 5V 会烧芯片 |
| GND | GND | 与板子共地 |
| SCK | **GPIO5** | |
| MOSI（SI） | **GPIO6** | |
| MISO（SO） | **GPIO7** | |
| CSN | **GPIO10** | |
| GDO0 | **GPIO3** | 收发完成信号，**必接** |
| GDO2 | 不接 | 本固件不用 |

这组脚避开了 USB 18/19、串口 20/21、BOOT 9、启动绑带脚 2/8 和 LED/Flash 12/13。
SPI 时钟 4MHz，杜邦线别太长。开机日志打印
`CC1101 found: partnum=0x00 version=0x14 ...`；打印 `not detected` 就是没认到模块
（查接线/供电），WiFi 与配网不受影响。

## 构建与烧录（ESP-IDF）

需要 ESP-IDF v5.x/v6.x（原 sg90 工程用 v6.0.1 实编译）。依赖只有两个托管组件
（espressif/mdns、espressif/cjson，首次构建自动拉取）和已 vendored 的
`components/dns_server`。

```bash
cd ESP32-CC1101-SubG-Chat
. $IDF_PATH/export.sh
idf.py set-target esp32c3
idf.py -p <PORT> flash monitor
```

`sdkconfig.defaults` 已锁死 **DIO + 4MB + 单 app 分区表**（合宙 CORE 的外置
Flash 是 2 线 DIO 模式，QIO 会起不来）。串口日志 115200。

> **排障：开机循环打印 `Invalid chip id. Expected 5 read 0. Bootloader for wrong chip?`
> 并反复 `TG0WDT_SYS_RST` 复位** —— 不是刷错芯片（Expected 5 就是 C3），是镜像头
> 为 QIO：ROM 用 DIO 把 bootloader 读进来能跑，bootloader 按头切到 QIO 后 Flash
> 读取全挂，芯片 ID 读成 0。注意 `sdkconfig.defaults` 只在**新生成** sdkconfig 时
> 生效，旧 sdkconfig 里的 QIO 不会被覆盖；烧录工具（esptool `--flash-mode` 或
> GUI 下载工具的 SPI MODE）也会改写镜像头。修复：`grep FLASHMODE sdkconfig`
> 确认是 `"dio"`，不是就删掉 sdkconfig 后 `idf.py set-target esp32c3` 重新构建；
> 或不重编，直接用 esptool 带 `--flash-mode dio` 重刷同一份 bin（写入时会改头）。
> C3 的 bootloader 偏移是 **0x0**，不是经典 ESP32 的 0x1000。

## 配网与使用

- **首次开机**（或连不上已存 WiFi 超过 15 秒）：板子开热点 **`SubG-Chat-Setup`**
  （无密码）。手机连上自动弹配网页；没弹就打开 `http://192.168.4.1`，填家里
  WiFi 的 SSID/密码 → 保存并重启。
- 连上后浏览器打开 **`http://subg-chat.local`**（或串口日志里的 IP）即聊天页：
  消息输入框 + 发送、收件箱、发件状态、频率/功率/名字设置。
- **改网络**：页面底部「WiFi 设置」，或运行中**长按 BOOT 键 3 秒**清凭据重启进
  配网（开机之后再长按；上电瞬间按住会进下载模式）。
- **与 Zero 互通**：Zero 端应用里频率选 **433.92 MHz** 预设（本模块匹配网络按
  433 调校，跨频段距离会塌到数米），功率任选（应用预设档位本固件都支持）。
  两边都保存设置后即可互发。

## REST API（给脚本/AI 用）

基础地址 `http://subg-chat.local`（或设备 IP）。全部返回 JSON，带 CORS，GET 就能
控制。默认无鉴权（局域网图省事）；要加口令改 `main.c` 顶部 `API_TOKEN`，之后
API 需带 `?key=口令` 或 `X-API-Key: 口令` 头。不要把设备直接暴露到公网。

```bash
curl http://subg-chat.local/api/status                  # WiFi/IP + CC1101/聊天概要
curl http://subg-chat.local/api/config                  # 当前射频配置与名字
curl "http://subg-chat.local/api/config?freq_mhz=433.92&power_dbm=10&name=Zero1"
curl -X POST http://subg-chat.local/api/config -H 'Content-Type: application/json' \
     -d '{"freq_mhz":433.92,"power_dbm":10,"name":"Zero1"}'
curl "http://subg-chat.local/api/chat/send?text=hello"  # 发一条消息 (异步排队)
curl -X POST http://subg-chat.local/api/chat/send -H 'Content-Type: application/json' \
     -d '{"text":"hello"}'
curl http://subg-chat.local/api/chat                    # 收件箱 + 发件状态
curl "http://subg-chat.local/api/chat?clear=1"          # 取后清空收件箱
curl http://subg-chat.local/api/regs                    # 寄存器转储 (调试)
curl -X POST http://subg-chat.local/api/wifi -H 'Content-Type: application/json' \
     -d '{"ssid":"你的WiFi","pass":"密码"}'              # 换网并重启
curl -X POST http://subg-chat.local/api/reboot
```

- `/api/config`：`freq_mhz`（300–348 / 387–464 / 779–928，实际建议 387–464）、
  `power_dbm`（-30…12，按频段 PA 表取档）、`name`（1–10 可打印 ASCII）、
  `rx`（1=监听 / 0=停）。频率/功率/名字存 NVS，重启保留。
- `/api/chat/send`：`text` 须可打印 ASCII，且正文+名块 ≤56 字节。异步排队，立即
  返回 token；上一条还在发时返回错误。
- `/api/chat`：`outbox.state` = queued / sending / **acked**（对方已确认）/
  **failed**（5 次无 ACK），`messages` 为最近 16 条
  （from/text/rssi_dbm/lqi/token/age_ms/legacy），另含 `tx_frames`/`last_tx_err`/
  `last_tx_marc` 发射统计便于排障。

## 协议（与 Zero 端源码逐项对齐）

- **射频**：2-FSK、2.4 kbps、频偏 25.4 kHz、同步字 `0x12AD` 16/16、变长包 + CRC +
  附加状态字节（RSSI/LQI）、无地址过滤；433 频段 PA 表与 Zero 端一致。
  RX 带宽放宽到 ~203 kHz（Zero 端同为 203k）覆盖两机晶振相对频偏；前导 4 字节
  给对端 FOC/位同步留收敛时间。关键修正（MCSM1=0x3C 收完保持 RX、聊天尾部寄存器
  兜底重写等）自 sg90 实测版原样保留，注释里有说明。
- **帧格式**：数据帧 `C3 D1 + token(3B 大端) + 载荷(≤56B)`，载荷可带发送者名块
  `[0x80|名长][名字][正文]`；应答帧 `C3 A1 + token(3B)`。
- **可靠性**：接收方对每个数据帧（含重复帧）在 240 ms 后回 ACK，按 token 去重
  （最近 64 个）；发送方等 ACK 1800 ms、最多 5 次、次间退避 80–200 ms。无魔数的
  老式裸帧也收下（标记 legacy，不回 ACK）。

## v1.1.0 接收可靠性修复（实测排障记录）

现象：pi→ESP32 突发失聪——连续几条消息 5 次重试全丢，ESP32 自己发一次后
又立刻恢复；RSSI -18 dBm 强信号下仍发生。根因：旧代码每读完一包就
`SFRX+SRX` 清 FIFO，而对端（Zero v1.0.3）ACK 连发 3 次（120 ms 间隔），
flush 经常撞上正在空中接收的下一帧。**TI 规定 SFRX 只能在 IDLE/溢出态发出**，
活跃接收中 flush 可能锁死解调器且 MARCSTATE 仍显示 RX，常规恢复路径永不触发。

修复：
- 读完包不再无条件 flush，剩余字节留待下轮；需要 flush 一律经
  `SIDLE→SFRX→SRX`（clean_rx_reset）
- GDO0 持续高 >350 ms（最长合法包 ≈227 ms）判为长度字节损坏的半包，干净复位
- ACK 连发 3 次（120 ms 间隔，与 Zero 端 5f51cf4 对齐）
- PKTCTRL1=0x6C 开 CRC_AUTOFLUSH，坏包硬件自丢
- 发射前简单 LBT（RSSI > -75 dBm 退避），减少半双工碰撞
- 30 s 无接收活动时干净重进一次 RX 兜底

## 重新刷固件保留 WiFi 配置

WiFi 凭据（NVS 命名空间 `subgchat`）与射频设置/名字（`cc1101`）存在独立的
NVS 分区（`partitions.csv` 固定在 0x9000，与 app 分区不重叠）：

- ✅ `idf.py flash`、esptool 只刷 bootloader/分区表/app 三个 bin → **配置保留**
- ❌ `idf.py erase-flash` / `esptool erase_flash` → 全擦，需重新配网
- ❌ 从 0x0 刷整片 merged bin（覆盖全 Flash）→ NVS 被覆盖
- ❌ 改动 partitions.csv 的 nvs 行（偏移/大小）→ 已存配置失效

分区表已用 `partitions.csv` 显式固定（布局与 IDF 单 app 默认表完全一致），
防止将来改配置时无意挪动 NVS。若之前用 QIO 头刷过导致启动循环，用
`--flash-mode dio` 重刷三个 bin 即可，不需要 erase-flash，配置不丢。

## 文件

```
CMakeLists.txt            IDF 工程
sdkconfig.defaults        DIO/4MB/自定义分区表等锁定项
partitions.csv            固定分区布局 (NVS 0x9000 不随刷机变)
components/dns_server/    配网 captive portal 用 DNS (vendored)
main/main.c               配网 + Web 聊天页 + REST API
main/cc1101.c/.h          CC1101 SPI 驱动 + 聊天引擎 (仅聊天模式)
main/idf_component.yml    mdns / cjson 托管组件
```