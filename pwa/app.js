'use strict';
// SubG-Chat PWA — Web Bluetooth 客户端
// 协议与 ESP32-CC1101-SubG-Chat-BLE 固件一致 (NUS UUID + JSON).
const SVC = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const TX  = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'; // write
const RX  = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'; // notify

const $ = id => document.getElementById(id);
const enc = new TextEncoder();
const dec = new TextDecoder();

let device = null, txChar = null, rxChar = null;
let connected = false;
let writeChain = Promise.resolve();
let cfgLoaded = false;
const messages = []; // {from,text,rssi,lqi,token,age,legacy,mine}

// ---- Web Bluetooth 可用性检查 ----
if (!navigator.bluetooth) {
  const b = $('banner');
  b.style.display = 'block';
  b.textContent = '此浏览器不支持 Web Bluetooth。请用 Chrome/Edge（桌面或 Android）；iOS 可用 Bluefy 等 WebBLE 浏览器。';
  $('connect').disabled = true;
}

// ---- 串行化 GATT 写操作 (并发写会抛错) ----
function writeCmd(obj) {
  if (!txChar) return Promise.reject(new Error('not connected'));
  const data = enc.encode(JSON.stringify(obj));
  writeChain = writeChain.then(() => txChar.writeValue(data)).catch(e => {
    console.warn('write failed', e);
  });
  return writeChain;
}

function setConnected(on) {
  connected = on;
  $('dot').classList.toggle('on', on);
  $('connect').textContent = on ? '断开' : '连接蓝牙';
  ['msg', 'send', 'clear', 'fq', 'pw', 'nm', 'cfg'].forEach(id => $(id).disabled = !on);
  if (!on) {
    $('status').innerHTML = '<span class="dot" id="dot"></span>未连接';
    $('statusDetail').textContent = '';
    cfgLoaded = false;
  }
}

async function connect() {
  if (connected) { if (device) device.gatt.disconnect(); return; }
  try {
    device = await navigator.bluetooth.requestDevice({
      filters: [{ services: [SVC] }],
      optionalServices: [SVC],
    });
    device.addEventListener('gattserverdisconnected', onDisconnected);
    $('status').innerHTML = '<span class="dot" id="dot"></span>连接中…';
    const server = await device.gatt.connect();
    const svc = await server.getPrimaryService(SVC);
    txChar = await svc.getCharacteristic(TX);
    rxChar = await svc.getCharacteristic(RX);
    await rxChar.startNotifications();
    rxChar.addEventListener('characteristicvaluechanged', onNotify);
    setConnected(true);
    $('status').innerHTML = '<span class="dot on" id="dot"></span>已连接 ' + (device.name || 'SubG-Chat-BLE');
    await writeCmd({ c: 'poll' });
  } catch (e) {
    console.warn(e);
    $('status').innerHTML = '<span class="dot" id="dot"></span>连接失败：' + e.message;
    setConnected(false);
  }
}

function onDisconnected() {
  setConnected(false);
  $('status').innerHTML = '<span class="dot" id="dot"></span>已断开';
  txChar = rxChar = null;
}

// ---- 事件处理 ----
function onNotify(ev) {
  let j;
  try { j = JSON.parse(dec.decode(ev.target.value)); } catch { return; }
  if (j.t === 'st') applyStatus(j);
  else if (j.t === 'msg') addMessage(j);
  else if (j.t === 'ob') applyOutbox(j);
}

function applyStatus(j) {
  const present = j.present;
  $('statusDetail').innerHTML = present
    ? `CC1101 已连接 · ${Number(j.fq).toFixed(2)} MHz · ${j.pw} dBm · 名字 ${escapeHtml(j.nm)} · RSSI ${j.rssi} dBm · ${j.rxon ? '监听中' : '已停听'} · 累计收 ${j.rx}`
    : '⚠ 未检测到 CC1101 模块（检查接线/3.3V 供电）';
  if (!cfgLoaded) {
    cfgLoaded = true;
    $('fq').value = String(j.fq);
    $('pw').value = String(j.pw);
    $('nm').value = j.nm || 'ESP32C3';
  }
  if (j.ob) applyOutbox(j.ob);
}

function applyOutbox(ob) {
  const s = ob.s || 'idle';
  const label = { idle: '空闲', queued: '排队中', sending: '发送中', acked: '对方已确认', failed: '5 次无应答' }[s] || s;
  $('outbox').innerHTML = '发件状态：<span class="pill ' + s + '">' + label + '</span>'
    + (ob.k ? ` · token ${ob.k} · 尝试 ${ob.a} 次` + (ob.x ? ` · 「${escapeHtml(ob.x)}」` : '') : '');
}

function addMessage(m) {
  messages.push({ from: m.f || '?', text: m.x || '', rssi: m.r, lqi: m.l, token: m.k, age: m.age, legacy: m.legacy });
  if (messages.length > 100) messages.shift();
  renderInbox();
}

function renderInbox() {
  const box = $('inbox');
  if (!messages.length) { box.innerHTML = '<div class="empty">收件箱（暂无）</div>'; return; }
  box.innerHTML = messages.map(m =>
    `<div class="msg"><span class="from">${escapeHtml(m.from)}</span> ${escapeHtml(m.text)}`
    + `<div class="meta">${m.rssi} dBm · LQI ${m.lqi} · ${Math.round((m.age || 0) / 1000)}s 前`
    + (m.legacy ? ' · 裸帧' : '') + `</div></div>`).join('');
  box.scrollTop = box.scrollHeight;
}

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

// ---- UI 事件 ----
$('connect').addEventListener('click', connect);

$('send').addEventListener('click', async () => {
  const t = $('msg').value.trim();
  if (!t) return;
  await writeCmd({ c: 'send', x: t });
  $('msg').value = '';
});
$('msg').addEventListener('keydown', e => { if (e.key === 'Enter') $('send').click(); });

$('clear').addEventListener('click', async () => {
  messages.length = 0; renderInbox();
  await writeCmd({ c: 'clear' });
});

$('cfg').addEventListener('click', async () => {
  await writeCmd({ c: 'cfg', nm: $('nm').value, fq: parseFloat($('fq').value), pw: parseInt($('pw').value, 10) });
  cfgLoaded = false; // 下次状态刷新回填
});

// ---- Service Worker (可安装/离线壳) ----
if ('serviceWorker' in navigator) {
  navigator.serviceWorker.register('sw.js').catch(() => {});
}