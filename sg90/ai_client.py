#!/usr/bin/env python3
"""AI / 脚本控制 SG90 的示例客户端 (只用标准库, 无需 pip 安装).

用法:
  python3 ai_client.py status
  python3 ai_client.py set 90
  python3 ai_client.py relative -20
  python3 ai_client.py pulse --delta 8 --hold-ms 1000
  python3 ai_client.py pulse --angle 30 --hold-ms 2500 --return-angle 90
  python3 ai_client.py sweep on|off
  python3 ai_client.py cc-status
  python3 ai_client.py cc-config --freq 433.92 --power 10 --mod gfsk
  python3 ai_client.py cc-tx --text hello
  python3 ai_client.py cc-tx --hex 01ABFF
  python3 ai_client.py cc-rx
  python3 ai_client.py cc-config --mode remote
  python3 ai_client.py cc-remote-rx
  python3 ai_client.py cc-remote-tx --replay
  python3 ai_client.py cc-remote-tx --code 0x123456 --bits 24 --bit-us 350 --repeat 4
  python3 ai_client.py --host 192.168.1.123 set 45

给大模型工具调用时, 等价的 HTTP 接口:
  GET  http://sg90.local/api/set?angle=90
  GET  http://sg90.local/api/status
任何能发 HTTP GET 的工具 (fetch / curl / 浏览器) 都能直接控制, 无需本脚本.
"""
import argparse, json, urllib.request

def call(host, path, data=None):
    url = f"http://{host}{path}"
    req = urllib.request.Request(
        url,
        data=json.dumps(data).encode() if data is not None else None,
        headers={"Content-Type": "application/json"},
        method="POST" if data is not None else "GET",
    )
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="sg90.local", help="设备地址, mDNS 名或 IP")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    s = sub.add_parser("set"); s.add_argument("angle", type=float)
    r = sub.add_parser("relative"); r.add_argument("delta", type=float)
    pu = sub.add_parser("pulse")
    g = pu.add_mutually_exclusive_group(required=True)
    g.add_argument("--delta", type=float, help="相对当前角转动, 可负数, 如 8")
    g.add_argument("--angle", type=float, help="转到绝对角度, 0..180")
    pu.add_argument("--hold-ms", type=int, default=1000, help="到位后停留毫秒数, 默认 1000")
    pu.add_argument("--return-angle", type=float, help="停留后恢复到的角度; 不填=动作前位置")
    w = sub.add_parser("sweep"); w.add_argument("onoff", choices=["on", "off"])
    sub.add_parser("cc-status")
    cc = sub.add_parser("cc-config")
    cc.add_argument("--freq", type=float, help="频率 MHz, 如 433.92")
    cc.add_argument("--power", type=int, help="发射功率 dBm, -30..12")
    cc.add_argument("--mod", choices=["2fsk", "gfsk", "ask", "4fsk", "msk"], help="调制方式")
    cc.add_argument("--rx", choices=["on", "off"], help="接收监听开关")
    cc.add_argument("--mode", choices=["packet", "remote", "chat"], help="数据包 / 遥控学码 / 聊天(SubG-Chat)模式")
    cc.add_argument("--chat-name", help="聊天模式本机名字, 1-10 可打印 ASCII")
    tx = sub.add_parser("cc-tx")
    tg = tx.add_mutually_exclusive_group(required=True)
    tg.add_argument("--text", help="发送文本 (<=61 字节)")
    tg.add_argument("--hex", help="发送 HEX, 如 01ABFF (<=61 字节)")
    rx = sub.add_parser("cc-rx")
    rx.add_argument("--clear", action="store_true", help="取后清除")
    sub.add_parser("cc-remote-rx")
    rt = sub.add_parser("cc-remote-tx")
    rtg = rt.add_mutually_exclusive_group(required=True)
    rtg.add_argument("--replay", action="store_true", help="重放上次捕获的波形")
    rtg.add_argument("--code", help="按协议1编码发送, 如 0x123456")
    rtg.add_argument("--timings", help="原始时序 us, 逗号分隔, 高低交替, 如 350,10850,350,1050")
    rt.add_argument("--bits", type=int, default=24, help="码长, 默认 24")
    rt.add_argument("--bit-us", type=int, default=350, help="基准脉宽 us, 默认 350")
    rt.add_argument("--repeat", type=int, help="重复帧数 (replay 默认 1, 编码/时序默认 4)")
    ch = sub.add_parser("cc-chat"); ch.add_argument("--clear", action="store_true", help="清空收件箱")
    cs = sub.add_parser("cc-chat-send"); cs.add_argument("--text", required=True, help="消息文本, 可打印 ASCII, 含名块 <=56 字节")
    a = p.parse_args()

    if a.cmd == "status":
        print(call(a.host, "/api/status"))
    elif a.cmd == "set":
        print(call(a.host, "/api/set", {"angle": a.angle}))
    elif a.cmd == "relative":
        print(call(a.host, f"/api/relative?delta={a.delta}"))
    elif a.cmd == "pulse":
        data = {"hold_ms": a.hold_ms}
        if a.delta is not None:
            data["delta"] = a.delta
        else:
            data["angle"] = a.angle
        if a.return_angle is not None:
            data["return_angle"] = a.return_angle
        print(call(a.host, "/api/pulse", data))
    elif a.cmd == "sweep":
        print(call(a.host, f"/api/sweep?on={1 if a.onoff == 'on' else 0}"))
    elif a.cmd == "cc-status":
        print(call(a.host, "/api/cc1101/status"))
    elif a.cmd == "cc-config":
        data = {}
        if a.freq is not None: data["freq_mhz"] = a.freq
        if a.power is not None: data["power_dbm"] = a.power
        if a.mod is not None: data["modulation"] = a.mod
        if a.rx is not None: data["rx"] = 1 if a.rx == "on" else 0
        if a.mode is not None: data["mode"] = a.mode
        if a.chat_name is not None: data["name"] = a.chat_name
        print(call(a.host, "/api/cc1101/config", data))
    elif a.cmd == "cc-tx":
        data = {"text": a.text} if a.text is not None else {"hex": a.hex}
        print(call(a.host, "/api/cc1101/tx", data))
    elif a.cmd == "cc-rx":
        print(call(a.host, f"/api/cc1101/rx?clear={1 if a.clear else 0}"))
    elif a.cmd == "cc-remote-rx":
        print(call(a.host, "/api/cc1101/remote/rx"))
    elif a.cmd == "cc-remote-tx":
        data = {}
        if a.replay:
            data["replay"] = 1
        elif a.code is not None:
            data.update({"code": a.code, "bits": a.bits, "bit_us": a.bit_us})
        else:
            data["timings"] = a.timings
        if a.repeat is not None:
            data["repeat"] = a.repeat
        print(call(a.host, "/api/cc1101/remote/tx", data))
    elif a.cmd == "cc-chat":
        print(call(a.host, f"/api/cc1101/chat?clear={1 if a.clear else 0}"))
    elif a.cmd == "cc-chat-send":
        print(call(a.host, "/api/cc1101/chat/send", {"text": a.text}))

if __name__ == "__main__":
    main()
