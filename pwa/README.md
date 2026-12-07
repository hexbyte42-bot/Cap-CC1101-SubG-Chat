# SubG-Chat PWA

可安装到手机/桌面的渐进式 Web 应用，通过 **Web Bluetooth** 连接
`ESP32-CC1101-SubG-Chat-BLE` 固件，经 CC1101 与 Cardputer Zero 的 SubG-Chat 互通。

## 浏览器支持（重要）

- ✅ Chrome / Edge（桌面 Windows/macOS/Linux、Android）
- ❌ **iOS Safari 不支持 Web Bluetooth**——iPhone/iPad 请用 [Bluefy](https://apps.apple.com/app/bluefy-web-ble-browser/id1492822055)
  等 WebBLE 浏览器打开本页
- 需 **HTTPS**（GitHub Pages 满足）或 `localhost`；`file://` 直接打开不行

## 部署到 GitHub Pages

仓库已带 `.github/workflows/deploy-pwa.yml`，把 `pwa/` 目录发布到 Pages。

1. 仓库 **Settings → Pages → Build and deployment → Source** 选 **GitHub Actions**
2. 推送 `pwa/` 改动（或手动跑 `deploy pwa` workflow）即自动部署
3. 访问 `https://<owner>.github.io/Cap-CC1101-SubG-Chat/`

本地预览：

```bash
cd pwa
python3 -m http.server 8080
# 浏览器开 http://localhost:8080 （localhost 视为安全上下文, 可用 Web Bluetooth）
```

## 使用

1. ESP32 烧录 `ESP32-CC1101-SubG-Chat-BLE` 固件并上电（广播名 `SubG-Chat-BLE`）
2. 打开 PWA → **连接蓝牙** → 选择 `SubG-Chat-BLE`
3. 发消息、看收件箱与发件状态（acked=对方确认 / failed=5 次无应答）
4. 「射频与名字」里设频率/功率/名字（两边频率须一致，433 模块用 433.92）

可「安装」到主屏（Chrome 地址栏安装图标 / 菜单「安装应用」），离线也能打开壳。

## 协议

见 `../ESP32-CC1101-SubG-Chat-BLE/README.md` 的 GATT 表。PWA 与固件用同一组
NUS UUID + JSON 命令/事件，`app.js` 顶部常量须与固件一致。

## 文件

```
index.html            界面
app.js                Web Bluetooth 逻辑 + 事件渲染
manifest.webmanifest  PWA 清单
sw.js                 service worker（离线壳）
icon-192/512.png      图标
```