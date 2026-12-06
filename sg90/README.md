# ESP32-C3（合宙 CORE）+ SG90 Web / AI 控制

一块合宙 CORE-ESP32C3 核心板驱动一个 SG90，外加一个 CC1101 433MHz 收发模块：浏览器滑杆控制、REST JSON 接口给 AI/脚本调用、热点配网（凭据存 NVS）。SG90 与 CC1101 互不影响，没接 CC1101 时舵机功能照常。

## 推荐路线：ESP-IDF（已实编译）

ESP-IDF 原生工程在 `idf/`，已用 ESP-IDF **v6.0.1** 为 esp32c3 实编译通过（app 984,656 字节，分区 1MB 余 6%），成品 bin 在 `flash-idf/`。

**方式 A：直接刷 merged bin（不用装 IDF）**

```bash
python -m esptool --chip esp32c3 -p COMx -b 460800 \
  --before default-reset --after hard-reset \
  write-flash --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 flash-idf/sg90-esp32c3-merged.bin
```

SHA256：merged `ba8a5777…fa9`，app `95d9bc93…372`（完整值见交付消息）。

> 修复记录：首个 pulse 版真机上 `/api/pulse` 报 404——`esp_http_server` 默认 `max_uri_handlers` 只有 8，本固件注册 16 个 handler，超出部分被静默拒绝（连兜底 `/*` 都没注册上）。已改为 24 并给每次注册加失败日志；开机日志会打印 `uri handlers registered` 计数。CC1101 版 handler 增至 22 个，上限已同步提到 32；加遥控接口后共 25 个，开机计数应为 **25**。同一个坑此前也影响 `/api/sweep`、`/api/calibrate`、`/api/reboot`（都在第 9 个之后），本版一并修好。

**方式 B：分文件刷**

```bash
python -m esptool --chip esp32c3 -p COMx -b 460800 write-flash \
  --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 flash-idf/bootloader.bin 0x8000 flash-idf/partition-table.bin \
  0x10000 flash-idf/sg90_web.bin
```

**方式 C：源码刷** —— 进 `idf/` 目录，`. $IDF_PATH/export.sh` 后 `idf.py set-target esp32c3 && idf.py -p COMx flash monitor`。sdkconfig.defaults 已锁死 DIO + 4MB + 单 app 分区表；依赖只有两个托管组件（espressif/mdns、espressif/cjson，首次构建自动拉取）和乐鑫官方 dns_server 组件（已 vendored 在 `idf/components/`）。

刷完看串口日志（115200）：无 WiFi 凭据时打印 AP 模式提示，连上网后打印 IP 和 `http://sg90.local`。之后的使用（配网、接口）与下文一致。

> Arduino 单文件版（`esp32c3-sg90-web.ino`）保留作参考，功能相同，但那版未在本机编译验证；以 IDF 版为准。

## 接线

| SG90 | 接到 |
|---|---|
| 橙/黄（信号） | **GPIO4**（板上标 IO04，第 28 脚） |
| 红（电源） | **外部 5V**（见下方供电警告） |
| 棕/黑（地） | GND，且与 ESP32 **共地** |

- 信号脚选 GPIO4 的原因：这块板上要避开的脚很多——GPIO18/19（简约款的 USB）、GPIO20/21（UART0 下载/日志）、GPIO12/13（板载 LED，且与 Flash 的 DIO 模式相关）、GPIO9（BOOT，上电拉低进下载模式）、GPIO8（下载时不能被外部拉低）。GPIO4/5/6/7 都可用，换脚改 `.ino` 顶部的 `SERVO_PIN` 即可。任意 GPIO 都能出 PWM，但全芯片同时最多 4 路。
- **供电警告（最常见的坑）**：SG90 不要用板子的 3.3V 供电——堵转电流约 650mA，会抖、会把 C3 拉复位。红线接独立 5V（≥1A 的 USB 充电头/充电宝，与板子分开供电或同源分线均可），两边地必须连在一起。5V 与 GND 之间就近并一个 470–1000µF 电解电容，抗转动时的电压跌落。
- 板子的 5V 排针（第 16/31 脚）与 Type-C 的 VBUS 相通，桌面调试、舵机空载时可以直接取电试转；带负载长期用还是走独立 5V。

### CC1101 模块接线（SPI）

| CC1101 | 接到 | 说明 |
|---|---|---|
| VCC | **3.3V** | 只能 3.3V，接 5V 会烧芯片 |
| GND | GND | 与板子共地 |
| SCK | **GPIO5** | |
| MOSI（SI） | **GPIO6** | |
| MISO（SO） | **GPIO7** | |
| CSN | **GPIO10** | |
| GDO0 | **GPIO3** | 收发完成信号，必接 |
| GDO2 | GPIO1 | 可选，本固件不用 |

- 这组脚避开了舵机 GPIO4、USB 18/19、串口 20/21、BOOT 9、启动绑带脚 2/8 和 LED/Flash 12/13；SPI 时钟 4MHz，杜邦线别太长。
- 开机日志会打印 `CC1101 found: partnum=0x00 version=0x14 ...`；若打印 `not detected` 就是没认到模块（查接线/供电），舵机与 WiFi 不受影响。

## 烧录（Arduino IDE）

1. 装 ESP32 板支持包（Arduino-ESP32 **3.x**），开发板选 **ESP32C3 Dev Module**。
2. **Flash Mode 必须选 DIO** —— 这块板的外置 Flash 是 2 线 DIO 模式，选 QIO 会起不来（官方文档注意事项 3）。
3. Flash Size 4MB，分区用默认即可（本程序不用文件系统）。
4. 经典款（带 CH343 串口芯片）：先装 CH343 驱动，否则下载失败；USB CDC On Boot 选 Disabled。
   简约款（USB 直连）：USB CDC On Boot 选 Enabled。
5. 打开 `esp32c3-sg90-web.ino` 直接上传。无第三方库依赖，只用 ESP32 核心自带的 WiFi/WebServer/DNSServer/Preferences/mDNS。

PlatformIO 用户：`board = esp32-c3-devkitm-1`，`board_build.flash_mode = dio`，其余同上。

## 配网

- **首次开机**（或连不上已存的 WiFi 超过 15 秒）：板子开热点 **`SG90-Setup`**（无密码）。手机连上后会自动弹出配网页；没弹出就浏览器打开 `http://192.168.4.1`。在页面里选/填家里 WiFi 的 SSID 和密码 → 保存并重启。
- 连上家里 WiFi 后：浏览器打开 **`http://sg90.local`** 或串口日志里打印的 IP，就是控制页（滑杆 + 0/45/90/135/180 按钮 + 相对转动 + 扫动 + 自定义动作面板：角度/停留时间/恢复位置 + CC1101 面板：频率/功率/调制配置、发送、接收显示）。
- **改网络**：控制页底部「WiFi 设置」，或运行中**长按 BOOT 键 3 秒**清掉凭据重启进配网（注意是开机之后再长按，上电瞬间按住会进下载模式）。
- 凭据、校准脉宽存在 NVS，掉电不丢；**角度不恢复上次位置——每次上电/重启固定回 0°**（固件 `BOOT_ANGLE`，开机日志会打印 `servo boot angle fixed at 0 deg`）。

## 给 AI 用的接口（REST / JSON）

基础地址 `http://sg90.local`（或设备 IP）。全部返回 JSON，带 CORS，GET 就能控制，任何能发 HTTP 请求的 AI 工具/函数调用都能直接用：

```bash
curl "http://sg90.local/api/status"            # {"ok":true,"angle":90,"current":90.0,...}
curl "http://sg90.local/api/set?angle=45"      # 转到 45°
curl -X POST http://sg90.local/api/set -H 'Content-Type: application/json' -d '{"angle":120}'
curl "http://sg90.local/api/relative?delta=-10"  # 往回转 10°
curl "http://sg90.local/api/pulse?delta=8&hold_ms=1000"  # 相对转 +8°，到位停 1000ms，再恢复到动作前位置
curl "http://sg90.local/api/pulse?angle=30&hold_ms=2000&return_angle=90"  # 转到 30°，停 2000ms，再恢复到 90°
curl -X POST http://sg90.local/api/pulse -H 'Content-Type: application/json' \
     -d '{"delta":8,"hold_ms":1000}'          # 同第一条 pulse 的 JSON 写法
curl "http://sg90.local/api/pulse?cancel=1"    # 取消正在执行的自定义动作，立即返回恢复角
curl "http://sg90.local/api/sweep?on=1"        # 扫动；on=0 停
curl -X POST http://sg90.local/api/calibrate -H 'Content-Type: application/json' \
     -d '{"min_us":500,"max_us":2500}'         # 校准 0°/180° 脉宽，存 NVS
curl -X POST http://sg90.local/api/wifi -H 'Content-Type: application/json' \
     -d '{"ssid":"你的WiFi","pass":"密码"}'     # 换网并重启
curl "http://sg90.local/api/cc1101/status"     # CC1101 状态: 是否认到/频率/功率/调制/RSSI
curl "http://sg90.local/api/cc1101/config?freq_mhz=433.92&power_dbm=10&modulation=gfsk"  # 改射频配置 (存 NVS)
curl "http://sg90.local/api/cc1101/tx?text=hello"   # 发一包文本
curl "http://sg90.local/api/cc1101/tx?hex=01ABFF"  # 发一包 HEX
curl "http://sg90.local/api/cc1101/rx"         # 取最近收到的一包 (hex/text/rssi/lqi/crc)
curl "http://sg90.local/api/cc1101/config?mode=remote"  # 切到遥控学码模式
curl "http://sg90.local/api/cc1101/remote/rx"  # 学到的遥控码/原始时序
curl "http://sg90.local/api/cc1101/remote/tx?replay=1"  # 重放上次学到的波形
curl "http://sg90.local/api/cc1101/remote/tx?code=0x123456&bits=24&bit_us=350&repeat=4"  # 按编码发射
```

Python 示例见 `ai_client.py`（纯标准库）：`python3 ai_client.py --host sg90.local set 90`，自定义动作：`python3 ai_client.py --host sg90.local pulse --delta 8 --hold-ms 1000`，CC1101：`cc-status` / `cc-config --freq 433.92 --power 10 --mod gfsk` / `cc-tx --text hello` / `cc-rx`

### 自定义动作 `/api/pulse`

Web 控制页的「自定义动作」面板与这个接口一一对应：选相对/绝对转动、填角度、填停留时间（**单位 ms**）、选恢复到动作前位置或指定角度。

- 参数二选一：`delta`（相对角度，可负数）或 `angle`（绝对角度 0–180）。
- 停留：`hold_ms`（毫秒），默认 1000，范围 0–3600000。**停留从舵机真正到位后开始计时**，不含转动耗时。
- 恢复：不带 `return_angle` 就回到动作开始前的位置；带了就回到该角度，并把它记为新的常驻位置（存 NVS）。
- 执行是异步的：接口立即返回，`/api/status` 的 `pulse` 字段报告 `active`、`stage`（moving/holding/returning）、`target`、`return_angle`、`hold_ms`、`remaining_ms`。动作期间发 `/api/set`、`/api/relative` 或开扫动都会取消它。

**局域网安全**：默认无鉴权（家里局域网图省事）。要加口令，把 `.ino` 顶部 `API_TOKEN` 改成非空字符串，之后 API 需带 `?key=口令` 或请求头 `X-API-Key: 口令`。不要把这块板直接暴露到公网。

### CC1101 收发 `/api/cc1101/*`

驱动是 ESP-IDF 原生 SPI 实现（`idf/main/cc1101.c`），SPI 事务格式与上电复位时序参考 ryan2625/ESP32-CC1101 的 IDF 指南，寄存器配置与 PA 功率表取自 SmartRC-CC1101 驱动的包模式。Web 控制页有对应面板。

- **默认射频配置**：433.92 MHz、GFSK、约 100 kBaud、同步字 0xD391、可变长包 + CRC + 附加状态字节（RSSI/LQI）、发射功率 +10 dBm。开机默认进 RX 监听。
- `GET /api/cc1101/status`：`present`（是否认到芯片，PARTNUM/VERSION）、`freq_mhz`、`power_dbm`、`modulation`、`rssi_dbm`、`rx_count`（累计收包数）。
- `/api/cc1101/config`（GET/POST）：`freq_mhz`（300–348 / 387–464 / 779–928）、`power_dbm`（-30…12，按频段 PA 表取档）、`modulation`（`gfsk`/`2fsk`/`ask`/`4fsk`/`msk`，或 `mod=0..4`）、`rx`（1=监听 / 0=停）。**配置存 NVS，重启保留。**
- `/api/cc1101/tx`（GET/POST）：`text` 或 `hex` 二选一，载荷 **≤61 字节**（64 字节 FIFO 要留长度字节与余量）。同步发送，发完自动回 RX。
- `GET /api/cc1101/rx`：最近一包的 `hex`、`text`（不可打印字节以 `.` 占位）、`rssi_dbm`、`lqi`、`crc_ok`、`age_ms`、`count`；`?clear=1` 取后清除。后台任务持续监听，只保留最近一包。
- **两种模式互斥**：`config` 的 `mode=packet`（默认，FIFO 包收发）与 `mode=remote`（遥控学码）寄存器配置不同，切换即重配芯片；模式存 NVS。数据包的 tx 在遥控模式下会报错，先切回来。

### 433 遥控学码 `/api/cc1101/remote/*`

遥控模式下 CC1101 配置为 ASK/OOK 异步串行（SmartRC 驱动的 ccmode=0 配置）：接收时 GDO0 输出解调后的原始波形，固件用 GPIO 中断记录边沿时序；发送时 GDO0 变成串行数据输入，由 ESP 按时序驱动调制器。Web 控制页 CC1101 面板里有模式切换、学码显示、重放与按编码发送。

- 切模式：`/api/cc1101/config?mode=remote`（或 `packet` 切回）。遥控模式下把遥控器对着模块按住约 1 秒。
- `GET /api/cc1101/remote/rx`：最近一帧捕获：`timings_us`（原始时序 µs，高/低交替）、`edges`，以及解码结果 `decoded`、`code`/`code_hex`、`bits`、`bit_us`、`tristate`（PT2262 三态串）。
- 解码只认 **RCSwitch 协议 1（EV1527/PT2262 家族**：同步 1:31、0=1:3、1=3:1，基准脉宽由同步段估算）；解不出也不怕，原始时序照样能重放——固定码/学习码遥控（道闸、插座、门铃等）学码+重放即可复制。
- `/api/cc1101/remote/tx`（GET/POST）三种发法：`replay=1` 重放上次捕获（捕获本身含遥控连发的重复帧，默认只播 1 遍）；`code=0x…&bits=24&bit_us=350&repeat=4` 按协议 1 合成；`timings=350,10850,…` 任意原始时序（µs，高/低交替，单次总时长 ≤3 秒）。任意模式下都能发，发完自动恢复原模式配置。
- **滚动码遥控（多数汽车钥匙、部分新道闸）学了也重放不了**：每次按键码都变，接收端只认新鲜码——这是协议层防重放，不是固件缺陷。
- Python：`cc-config --mode remote`、`cc-remote-rx`、`cc-remote-tx --replay`、`cc-remote-tx --code 0x123456`。

- **频段提醒**：模块是 433 的，寄存器虽然能把频率写到 868/915，但模块的匹配网络和天线只按 433 调过，跨频段收发距离会塌到数米量级且谐波滤不掉；`freq_mhz` 实际只建议在 387–464 内调。两台设备（或一台设备和另一个 CC1101 节点）配置一致（频率/调制/同步字）才能互通；433 遥控器的原始 OOK 波形不是这种包格式，不能直接用本接口解码遥控器，需要的话另说。

### 与 Cap-CC1101-SubG-Chat 互通（聊天模式）`/api/cc1101/chat*`

聊天模式与 CardputerZero 上的 Cap-CC1101-SubG-Chat 应用（github.com/CardputerZero/Cap-CC1101-SubG-Chat）双向发消息，协议读自其源码并逐项对齐：

- 射频：2-FSK、2.4 kbps、频偏 25.4 kHz、RX 带宽 58 kHz、同步字 `0x12AD`、前导 2 字节、变长包 + CRC + 状态字节、无地址过滤；433 频段 PA 表与该应用一致。
- 帧格式：数据帧 `C3 D1 + token(3B 大端) + 载荷(≤56B)`，载荷可带发送者名块 `[0x80|名长][名字][正文]`；应答帧 `C3 A1 + token(3B)`。接收方对每个数据帧（含重复帧）在 240 ms 后回 ACK 并按 token 去重（最近 64 个）；发送方等 ACK 1800 ms、最多 5 次、次间退避 80–200 ms。无魔数的老式裸帧也收下（标记 legacy，不回 ACK）。
- 用法：先 `/api/cc1101/config?mode=chat`（频率须与 Zero 应用里选的预设一致——本模块是 433 的，两边都选 **433.92 MHz**；功率任选，应用预设档位本固件都支持）。本机名字 `/api/cc1101/config?name=ESP32C3`（1–10 可打印 ASCII，存 NVS，默认 `ESP32C3`；对方屏幕上会显示这个名字，对方若设了名字这边也能看到）。
- 发消息：`/api/cc1101/chat/send?text=hello`（GET/POST，异步排队；正文须可打印 ASCII，且正文+名块 ≤56 字节）。状态查 `/api/cc1101/chat` 的 `outbox.state`：queued → sending → **acked**（对方已确认）/ **failed**（5 次无 ACK）。
- 收消息：`GET /api/cc1101/chat` 返回最近 16 条 `messages`（from/text/rssi_dbm/lqi/token/age_ms/legacy），`?clear=1` 清空。Web 页聊天区可直接发消息、看收件箱和发件状态。
- 聊天模式下数据包模式的 tx/rx 接口停用（模式互斥），切回 `mode=packet` 即恢复。消息只存内存，重启即失（与对方应用一致，仅当前会话）。
- Python：`cc-config --mode chat`、`cc-config --chat-name Zero1`、`cc-chat-send --text hello`、`cc-chat`。

## 细节

- 转动是平滑的：固件以约 100°/s 走向目标角，减少 SG90 猛冲的抖动和电流冲击；`/api/status` 里 `angle` 是目标角、`current` 是当前实际角。
- SG90 个体差异大：如果 0°/180° 到不了位或顶死嗡嗡响，用 `/api/calibrate` 微调 `min_us`/`max_us`（常见范围 400–600 / 2400–2600）。
- 板载 LED 在 GPIO12/13，本程序没占用，需要状态灯可自行加。
