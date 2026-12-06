# SG90 + CC1101 固件 API 参考（v1.4.0）

设备：合宙 CORE-ESP32C3 + SG90 舵机（GPIO4）+ CC1101 433MHz 模块。
所有接口返回 JSON。固件版本通过 `/api/status` 的 `fw` 字段确认。

## 通用约定

- 地址：局域网 `http://sg90.local` 或 `http://<设备IP>`；配网热点模式下为 `http://192.168.4.1`。
- 方法：标注 GET|POST 的接口两种都行。GET 用 query 参数；POST 可用 query、表单（`application/x-www-form-urlencoded`）或 JSON body，字段名相同。
- 参数读取顺序：固件对每个参数依次在 query、JSON、表单里找，找到第一个为准。
- 鉴权：默认无。固件编译时在 `main.c` 设了 `API_TOKEN` 才启用，启用后请求带 `?key=<token>` 或请求头 `X-API-Key: <token>`。
- 出错统一返回 `{"ok":false,"error":"..."}`；未知路径返回 404 同格式。
- 配套命令行客户端 `ai_client.py`（纯标准库）：`python3 ai_client.py --host sg90.local <子命令>`，子命令与接口的对照见文末。

## 舵机

### GET /api/status
设备与舵机状态（多数写接口也返回同一份）。
```json
{"ok":true,"fw":"1.4.0","angle":0,"current":0.0,"min_us":500,"max_us":2500,
 "pin":4,"sweep":false,"mode":"STA","ssid":"...","ip":"192.168.1.25","rssi":-35,
 "pulse":{"active":false,"stage":"idle","target":0,"return_angle":0,"hold_ms":0,"remaining_ms":0}}
```
`angle` 目标角，`current` 当前实际角（平滑移动中）；`pulse.stage`：idle/moving/holding/returning。

### GET|POST /api/set?angle=<0..180>
转到绝对角度。转动是平滑的（约 100°/s）。返回 status。
执行 pulse 期间调用会取消 pulse。

### GET|POST /api/relative?delta=<-180..180>
相对当前目标角增减。返回 status。执行 pulse 期间调用会取消 pulse。

### GET|POST /api/pulse
自定义动作：转到目标位置 → 停留 → 返回。异步执行，进度看 `/api/status` 的 `pulse` 对象。
参数（二选一，必传其一）：
- `delta=<度>` 相对移动，或 `angle=<度>` 绝对目标
- `hold_ms=<毫秒>` 停留时长，默认 1000，范围 0..3600000。**停留从舵机实际到位后才开始计时**，不含路途时间
- `return_angle=<度>` 可选：不传 = 返回动作前的位置；传了 = 返回到该角度，并把它存为新的常驻位置
- `cancel=1`：中止正在执行的 pulse，立即进入返回阶段

示例（到 27°，停 200ms，回 0°）：
```
curl "http://sg90.local/api/pulse?angle=27&hold_ms=200&return_angle=0"
curl -X POST http://sg90.local/api/pulse -H 'Content-Type: application/json' \
  -d '{"angle":27,"hold_ms":200,"return_angle":0}'
```

### GET|POST /api/sweep?on=<0|1>
开/关连续扫动（在 min/max 脉宽对应角度间往返）。返回 status。

### POST /api/calibrate
校准舵机脉宽（存 NVS）：`min_us`、`max_us` 任意传其一或都传（SG90 常见 500/2500）。返回 status。

## 系统

### POST /api/wifi
保存 WiFi 并重启切换到 STA：`ssid`（必填）、`pass`。网页配网（`/wifi` 页）走同一逻辑。
运行时长按 BOOT（GPIO9）3 秒清 WiFi 凭据重启回配网模式。

### POST /api/reboot
立即重启（`esp_restart`）。上电/重启后舵机固定回 0°（不读 NVS 角度）。

## CC1101 通用

三种工作模式互斥，切换后寄存器配置整体更换，模式存 NVS：
`packet`（数据包收发）/ `remote`（433 遥控学码重放）/ `chat`（与 Cap-CC1101-SubG-Chat 互通）。

### GET /api/cc1101/regs（v1.4.4+）
只读寄存器转储：`regs` 为配置寄存器 0x00–0x2E 的当前活体值（十进制键值），外加 `marcstate/rssi_raw/rxbytes/pktstatus`。供在芯片层面核对实际写入的配置，如 chat 模式下 MCSM1（0x17）应为 60（0x3C）、MDMCFG4（0x10）应为 134（0x86）、MDMCFG1（0x13）应为 32（0x20）。

### GET /api/cc1101/status
```json
{"ok":true,"present":true,"partnum":0,"version":20,"freq_mhz":433.92,"power_dbm":10,
 "modulation":1,"modulation_name":"GFSK","rssi_dbm":-83,"marcstate":13,"rx_on":true,
 "rx_count":1,"mode":"packet","remote_count":0,
 "chat_name":"ESP32C3","chat_rx_count":0,"chat_out_state":"failed","chat_out_token":9650572}
```
- `present:false` = 没检测到模块（接线/供电问题），射频功能整体禁用，舵机与 WiFi 不受影响。真芯片 `partnum=0, version=0x14`（JSON 里是十进制 20）。
- `marcstate`：13=RX 监听中，1=IDLE。
- `rssi_dbm`：当前信道 RSSI（RX 时有效）。

### GET|POST /api/cc1101/config
改射频参数（均存 NVS），返回同 status 的 JSON；参数可任意组合：
| 参数 | 说明 |
|---|---|
| `freq_mhz` | 300–348 / 387–464 / 779–928。模块是 433 的，实际只建议 387–464 内 |
| `power_dbm` | -30..12，按频段 PA 表取档 |
| `modulation` | 名称：`gfsk`/`2fsk`/`ask`/`4fsk`/`msk`（或用 `mod=0..4`）。仅 packet 模式有效；chat 模式固定 2-FSK（传 2fsk 视为无操作） |
| `mode` | `packet` / `remote` / `chat` |
| `name` | chat 模式本机名字，1–10 可打印 ASCII，存 NVS |
| `rx` | 1=进 RX 监听，0=停（IDLE）。chat 模式发送引擎挂在接收任务上，`rx=0` 时 chat 也发不了 |

## 数据包模式（mode=packet）

默认配置：433.92 MHz、GFSK、约 100 kBaud、同步字 0xD391、可变长包 + CRC + 附加状态字节（RSSI/LQI），载荷 ≤61 字节。

### GET|POST /api/cc1101/tx
同步发送一包，发完自动回 RX。参数二选一：`text=<文本>` 或 `hex=<如 01ABFF>`。
返回 `{"ok":true,"sent":<字节数>}`。非 packet 模式调用报错。

### GET /api/cc1101/rx?clear=<0|1>
最近收到的一包：
```json
{"ok":true,"available":true,"count":1,"len":7,"hex":"F2F65349F7790A","text":"..SI.y.",
 "rssi_dbm":-84,"lqi":127,"crc_ok":false,"age_ms":226507}
```
`clear=1` 取后清除。无包时 `{"ok":true,"available":false}`。注意 `crc_ok:false` 的包多为噪声误锁，仅供诊断。

## 遥控模式（mode=remote，433 OOK 学码/重放）

CC1101 配置为 ASK/OOK 异步串行：GDO0 输出解调波形，GPIO 中断记录边沿时序。
解码支持 RCSwitch 协议 1（EV1527/PT2262：同步 1:31、0=1:3、1=3:1）。
**滚动码遥控（多数汽车钥匙等）学了也重放不了**，是协议防重放。

### GET /api/cc1101/remote/rx?clear=<0|1>
最近捕获的一帧：
```json
{"ok":true,"available":true,"count":3,"edges":50,"age_ms":1200,"decoded":true,
 "code":1194684,"code_hex":"0x123ABC","bits":24,"bit_us":350,"tristate":"0F1...",
 "timings_us":[350,10850,1050,350,...]}
```
`timings_us` 高/低交替（µs，从高电平开始）；解不出协议 1 时 `decoded:false`，但原始时序仍可重放。

### GET|POST /api/cc1101/remote/tx
三种发法（任意模式可调用，发完恢复原模式配置）：
- `replay=1`：重放上次捕获；`repeat` 默认 1（捕获本身含遥控连发的重复帧）
- `code=0x123ABC&bits=24&bit_us=350&repeat=4`：按协议 1 合成（bits 4..32，bit_us 50..2000）
- `timings=350,10850,...`：原始时序 µs，高/低交替，单次总时长 ≤3 秒，`repeat` 默认 4（范围 1..16）

## 聊天模式（mode=chat，与 Cap-CC1101-SubG-Chat 互通）

协议对齐 CardputerZero 的 Cap-CC1101-SubG-Chat 应用源码：2-FSK、2.4 kbps、频偏 25.4 kHz、RX 带宽约 203 kHz、同步字 0x12AD、前导 4 字节、变长包 + CRC。数据帧 `C3 D1 + token(3B) + 载荷≤56B`（可带发送者名块），应答帧 `C3 A1 + token`；接收方 240 ms 后回 ACK 并按 token 去重，发送方等 ACK 1800 ms、最多 5 次。
**频率必须与 Zero 应用里选的预设一致**（433 模块用 433.92）；消息仅存内存，重启即失。

### GET|POST /api/cc1101/chat/send?text=<消息>
排队发送一条（异步，后台带 ACK 重试）。文本须可打印 ASCII，且文本 + 名块（1+名字长度）≤56 字节。上一条还在发时再调返回错误。
返回 `{"ok":true,"token":9650572,"state":"queued"}`。

### GET /api/cc1101/chat?clear=<0|1>
收件箱（最近 16 条）+ 发件状态 + 发射诊断：
```json
{"ok":true,"name":"ESP32C3","rx_count":0,"tx_frames":10,"last_tx_err":0,"last_tx_marc":1,
 "outbox":{"state":"failed","token":9650572,"attempts":5,"text":"hi"},
 "messages":[{"from":"Zero","text":"hello","rssi_dbm":-60,"lqi":80,"token":123456,"age_ms":5000,"legacy":false}]}
```
- `outbox.state`：idle / queued / sending / acked（对方已确认）/ failed（5 次无 ACK）
- `tx_frames`：累计真正发出的帧数；`last_tx_err`：最近发射错误码（0=无错）；`last_tx_marc`：最近发射后记录的 MARCSTATE
- `messages[].legacy`：无 C3 魔数的老式裸帧（收下但不回 ACK）
- `clear=1` 清空收件箱
串口日志（tag `cc1101`）同步输出：`chat TX token=0x…… -> ACKED / no ACK after 5 attempts`、`chat RX from=…`。

## ai_client.py 子命令对照

| 子命令 | 接口 |
|---|---|
| `status` | GET /api/status |
| `set <角度>` / `relative <增量>` | /api/set、/api/relative |
| `pulse --angle/--delta --hold-ms --return-angle` | /api/pulse |
| `sweep on/off` | /api/sweep |
| `cc-status` | /api/cc1101/status |
| `cc-config --freq --power --mod --mode --chat-name --rx` | /api/cc1101/config |
| `cc-tx --text/--hex` | /api/cc1101/tx |
| `cc-rx [--clear]` | /api/cc1101/rx |
| `cc-remote-rx` | /api/cc1101/remote/rx |
| `cc-remote-tx --replay/--code/--timings` | /api/cc1101/remote/tx |
| `cc-chat [--clear]` | /api/cc1101/chat |
| `cc-chat-send --text` | /api/cc1101/chat/send |
