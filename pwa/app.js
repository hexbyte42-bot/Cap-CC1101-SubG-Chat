'use strict';
// SubG-Chat PWA — Web Bluetooth 客户端（对话气泡 UI，调试/配置收进设置弹层）
// 协议与 ESP32-CC1101-SubG-Chat-BLE 固件一致 (NUS UUID + JSON).
const SVC = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const TX  = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'; // write
const RX  = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'; // notify

const $ = id => document.getElementById(id);
const enc = new TextEncoder();
const dec = new TextDecoder();

// ---- 视口适配: body 用 position:fixed;inset:0 直接贴合布局视口 (不依赖 dvh 换算,
// 安装版重载后也精确), 仅在键盘弹起时用 visualViewport 收缩, 保证输入栏始终可见 ----
function fitHeight() {
  const vv = window.visualViewport;
  if (!vv) return;
  const b = document.body;
  const keyboard = (window.innerHeight - vv.height) > 120;
  if (keyboard) {
    b.style.bottom = 'auto';
    b.style.height = Math.round(vv.height) + 'px';
    b.style.top = Math.round(vv.offsetTop) + 'px';
  } else {
    b.style.height = ''; b.style.top = ''; b.style.bottom = '';  /* 回到 inset:0 */
  }
}
if (window.visualViewport) {
  visualViewport.addEventListener('resize', fitHeight);
  visualViewport.addEventListener('scroll', fitHeight);
}
window.addEventListener('resize', fitHeight);
window.addEventListener('orientationchange', fitHeight);
window.addEventListener('load', fitHeight);
fitHeight();
// 安装版 (standalone) 重载后视口尺寸可能晚一拍才稳定, 补几次重算
requestAnimationFrame(fitHeight);
setTimeout(fitHeight, 300);

let device = null, txChar = null, rxChar = null;
let connected = false, cfgLoaded = false;
let writeChain = Promise.resolve();
let localId = 0;
const messages = []; // {dir:'in'|'out', from,text,rssi,lqi,token,age,legacy,status,attempts,id}

// ---- 可用性检查 ----
if (!navigator.bluetooth) {
  const b = $('banner');
  b.style.display = 'block';
  b.textContent = '此浏览器不支持 Web Bluetooth。请用 Chrome/Edge（桌面或 Android）；iOS 可用 Bluefy 等 WebBLE 浏览器。';
  $('connect').disabled = true;
}

// ---- 串行化 GATT 写 ----
function writeCmd(obj) {
  if (!txChar) return Promise.reject(new Error('not connected'));
  const data = enc.encode(JSON.stringify(obj));
  writeChain = writeChain.then(() => txChar.writeValue(data)).catch(e => console.warn('write failed', e));
  return writeChain;
}

function setConnected(on) {
  connected = on;
  $('dot').classList.toggle('on', on);
  $('connLabel').textContent = on ? '已连接' : '未连接';
  $('connect').textContent = on ? '断开' : '连接';
  ['msg', 'send', 'fq', 'pw', 'nm', 'cfg'].forEach(id => $(id).disabled = !on);
  if (!on) { $('statusDetail').textContent = '未连接'; cfgLoaded = false; }
}

async function connect() {
  if (connected) { if (device) device.gatt.disconnect(); return; }
  try {
    device = await navigator.bluetooth.requestDevice({ filters: [{ services: [SVC] }], optionalServices: [SVC] });
    device.addEventListener('gattserverdisconnected', onDisconnected);
    $('connLabel').textContent = '连接中…';
    const server = await device.gatt.connect();
    const svc = await server.getPrimaryService(SVC);
    txChar = await svc.getCharacteristic(TX);
    rxChar = await svc.getCharacteristic(RX);
    await rxChar.startNotifications();
    rxChar.addEventListener('characteristicvaluechanged', onNotify);
    setConnected(true);
    $('connLabel').textContent = device.name || 'SubG-Chat-BLE';
    await writeCmd({ c: 'poll' });
  } catch (e) {
    console.warn(e);
    $('connLabel').textContent = '连接失败';
    setConnected(false);
  }
}

function onDisconnected() {
  setConnected(false);
  txChar = rxChar = null;
}

// ---- 事件 ----
function onNotify(ev) {
  let j; try { j = JSON.parse(dec.decode(ev.target.value)); } catch { return; }
  if (j.t === 'st') applyStatus(j);
  else if (j.t === 'msg') addIncoming(j);
  else if (j.t === 'ob') applyOutbox(j);
}

function applyStatus(j) {
  $('statusDetail').innerHTML = j.present
    ? `CC1101 已连接<br>${Number(j.fq).toFixed(2)} MHz · ${j.pw} dBm · 名字 ${escapeHtml(j.nm)}<br>RSSI ${j.rssi} dBm · ${j.rxon ? '监听中' : '已停听'} · 累计收 ${j.rx}`
    : '⚠ 未检测到 CC1101 模块（检查接线/3.3V 供电）';
  if (!cfgLoaded) { cfgLoaded = true; $('fq').value = String(j.fq); $('pw').value = String(j.pw); $('nm').value = j.nm || 'ESP32C3'; }
  if (j.ob) applyOutbox(j.ob);
}

function applyOutbox(ob) {
  // 找到对应的气泡: 先按 token, 再按“待绑定+同文本”
  let m = messages.find(x => x.dir === 'out' && x.token != null && x.token === ob.k);
  if (!m) m = messages.find(x => x.dir === 'out' && x.token == null && x.text === ob.x);
  if (m) { m.token = ob.k; m.status = ob.s; m.attempts = ob.a; render(); }
}

function addIncoming(m) {
  messages.push({ dir: 'in', from: m.f || '?', text: m.x || '', rssi: m.r, lqi: m.l, token: m.k, age: m.age, legacy: m.legacy });
  trim(); render();
}

function addOutgoing(text) {
  messages.push({ dir: 'out', text, token: null, status: 'pending', attempts: 0, id: ++localId });
  trim(); render();
}

function trim() { if (messages.length > 150) messages.splice(0, messages.length - 150); }

const outLabel = { pending: '发送中…', queued: '排队中…', sending: '发送中…', acked: '已确认', failed: '失败·无应答' };

function render() {
  const t = $('thread');
  if (!messages.length) { t.innerHTML = '<div class="empty">还没有消息<br>连接蓝牙后开始聊天</div>'; return; }
  t.innerHTML = messages.map(m => {
    if (m.dir === 'in') {
      const meta = `${m.rssi} dBm · LQI ${m.lqi} · ${Math.round((m.age || 0) / 1000)}s 前` + (m.legacy ? ' · 裸帧' : '');
      return `<div class="row in"><div class="from">From ${escapeHtml(m.from)}</div>`
        + `<div class="bubble">${escapeHtml(m.text)}</div><div class="meta">${meta}</div></div>`;
    }
    const cls = m.status === 'failed' ? 'failed' : (m.status === 'acked' ? 'acked' : 'pending');
    const meta = (outLabel[m.status] || m.status) + (m.attempts ? ` · 尝试 ${m.attempts}` : '');
    return `<div class="row out"><div class="bubble">${escapeHtml(m.text)}</div>`
      + `<div class="meta ${cls}">${meta}</div></div>`;
  }).join('');
  t.scrollTop = t.scrollHeight;
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

// ---- UI 事件 ----
$('connect').addEventListener('click', connect);
$('connect2').addEventListener('click', connect);

$('send').addEventListener('click', async () => {
  const t = $('msg').value.trim();
  if (!t || !connected) return;
  addOutgoing(t);
  $('msg').value = '';
  await writeCmd({ c: 'send', x: t });
});
$('msg').addEventListener('keydown', e => { if (e.key === 'Enter') $('send').click(); });

$('cfg').addEventListener('click', async () => {
  await writeCmd({ c: 'cfg', nm: $('nm').value, fq: parseFloat($('fq').value), pw: parseInt($('pw').value, 10) });
  cfgLoaded = false;
});

$('clear').addEventListener('click', async () => {
  messages.length = 0; render();
  if (connected) await writeCmd({ c: 'clear' });
});

// 设置弹层
const overlay = $('overlay');
$('gear').addEventListener('click', () => overlay.classList.add('open'));
$('closeSettings').addEventListener('click', () => overlay.classList.remove('open'));
overlay.addEventListener('click', e => { if (e.target === overlay) overlay.classList.remove('open'); });

// ---- 自定义下拉刷新 (pinned shell 下 body 不滚, 原生 PTR 失效, 故在对话区自实现) ----
const thread = $('thread'), ptr = $('ptr'), ptrIcon = $('ptrIcon'), ptrText = $('ptrText');
const PTR_THRESH = 70;
let pStartY = null, pDist = 0, pRefreshing = false;

function resetPull() {
  thread.style.transition = 'transform .2s'; ptr.style.transition = 'transform .2s';
  thread.style.transform = ''; ptr.style.transform = '';
  ptr.classList.remove('spin'); ptrIcon.textContent = '↓'; ptrText.textContent = '下拉刷新';
  pDist = 0;
}
thread.addEventListener('touchstart', e => {
  if (pRefreshing) return;
  thread.style.transition = ''; ptr.style.transition = '';
  if (thread.scrollTop <= 0) { pStartY = e.touches[0].clientY; pDist = 0; }
  else pStartY = null;
}, { passive: true });
thread.addEventListener('touchmove', e => {
  if (pStartY == null || pRefreshing) return;
  const dy = e.touches[0].clientY - pStartY;
  if (dy <= 0 || thread.scrollTop > 0) { resetPull(); pStartY = null; return; }
  pDist = Math.min(dy * 0.5, 110);
  thread.style.transform = `translateY(${pDist}px)`;
  ptr.style.transform = `translateY(${pDist - 52}px)`;
  const ready = pDist >= PTR_THRESH;
  ptrText.textContent = ready ? '释放刷新' : '下拉刷新';
  ptrIcon.textContent = ready ? '↻' : '↓';
  if (e.cancelable) e.preventDefault();
}, { passive: false });
thread.addEventListener('touchend', () => {
  if (pStartY == null) return;
  if (pDist >= PTR_THRESH) {
    pRefreshing = true;
    thread.style.transition = 'transform .2s'; ptr.style.transition = 'transform .2s';
    thread.style.transform = 'translateY(52px)'; ptr.style.transform = 'translateY(0)';
    ptr.classList.add('spin'); ptrIcon.textContent = '↻'; ptrText.textContent = '刷新中…';
    setTimeout(() => location.reload(), 350);
  } else resetPull();
  pStartY = null;
});
thread.addEventListener('touchcancel', () => { resetPull(); pStartY = null; });

// ---- Service Worker ----
if ('serviceWorker' in navigator) navigator.serviceWorker.register('sw.js').catch(() => {});