# ESP32-CC1101-SubG-Chat-BLE

ESP32-C3 + CC1101 的 **BLE 桥接固件**：浏览器 PWA 通过 Web Bluetooth 连本机，
经 CC1101 Sub-GHz 与 CardputerZero 的 Cap-CC1101-SubG-Chat 互发消息。

与 `../ESP32-CC1101-SubG-Chat`（WiFi 网页版）是**两个独立固件**，共用同一套
`cc1101.c` 聊天引擎与射频协议。本固件**只用 BLE（NimBLE），不启用 WiFi**——
避免 WiFi/BLE 共存抢同一射频，省内存、更稳，也无需配网（蓝牙配对即连接）。

> 改 `cc1101.c` 时记得两个工程同步（目前是拷贝共享）。

## 接线（与 WiFi 版相同）

| CC1101 | ESP32-C3 |
|---|---|
| VCC | 3.3V（勿接 5V）|
| GND | GND |
| SCK | GPIO5 |
| MOSI/SI | GPIO6 |
| MISO/SO | GPIO7 |
| CSN | GPIO10 |
| GDO0 | GPIO3（必接）|

## 构建烧录

```bash
cd ESP32-CC1101-SubG-Chat-BLE
. $IDF_PATH/export.sh
idf.py set-target esp32c3
idf.py -p <PORT> flash monitor
```

`sdkconfig.defaults` 锁定 DIO + 4MB + 自定义分区表 + NimBLE。开机广播名
**`SubG-Chat-BLE`**，串口打印 `advertising as 'SubG-Chat-BLE'`。

## GATT 协议（NUS 风格 UUID + JSON）

```
service  6e400001-b5a3-f393-e0a9-e50e24dcca9e
TX write 6e400002-b5a3-f393-e0a9-e50e24dcca9e   PWA -> ESP32
RX notify 6e400003-b5a3-f393-e0a9-e50e24dcca9e  ESP32 -> PWA
```

PWA 写 TX（JSON 命令）：

| 命令 | 作用 |
|---|---|
| `{"c":"send","x":"hello"}` | 发一条消息（≤56 可打印 ASCII，异步等 ACK）|
| `{"c":"cfg","nm":"Zero1","fq":433.92,"pw":10}` | 改名字/频率/功率（存 NVS，字段可省略）|
| `{"c":"clear"}` | 清空收件箱 |
| `{"c":"poll"}` | 立即回一帧状态 |

ESP32 通知 RX（JSON 事件）：

| 事件 | 内容 |
|---|---|
| `{"t":"st",...}` | 状态：present/fq/pw/nm/rssi/rxon/rx + ob（发件）|
| `{"t":"msg","f","x","r","l","k","age","legacy"}` | 新收到的消息 |
| `{"t":"ob","s","k","a","x"}` | 发件状态变化（queued/sending/acked/failed）|

固件每 200ms 轮询聊天引擎，有新消息/发件状态变化即通知，另每 2s 推一帧状态。
 preferred MTU 247；消息事件 JSON 约 100 字节，需协商 MTU ≥ ~110（Chrome 桌面/
Android 通常自动协商到 ≥185）。

## 配对

默认开放 GATT（just-works，无密码），PWA 点「连接蓝牙」选 `SubG-Chat-BLE` 即可。
绑定信息存 NVS（`CONFIG_BT_NIMBLE_NVS_PERSIST`），重刷 app 不丢。要加密码可在
`main.c` 配置 `ble_hs_cfg.sm_*`（IO cap / bonding / MITM）。

## 限制

- Web Bluetooth 仅 Chrome/Edge（桌面 + Android）；**iOS Safari 不支持**，可用
  Bluefy 等 WebBLE 浏览器壳。
- 需 HTTPS 上下文（GitHub Pages 满足）；本地 `file://` 不行，需 `https://` 或
  `localhost`。
- 与 WiFi 版二选一烧录（同一硬件不能同时跑两个固件）。