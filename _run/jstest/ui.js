
/* ============================================================================
 * UI
 * ==========================================================================*/
if (typeof module !== "undefined") { /* node 测试时只取上一个 script */ }

var state = { bytes: makeDown(1, 0, 0, 0, -0.2, 0, 0), sel: -1, serial: null, reader: null,
              loopTimer: 0, ws: null, subs: {}, rows: {}, counts: {}, hz: {}, wsT0: 0,
              paused: false, logMax: 400 };

function $(id) { return document.getElementById(id); }
function pad(v, n) { var s = String(v); while (s.length < n) s = " " + s; return s; }

function logLine(cls, text) {
  var box = $("log"), t = new Date();
  var stamp = String(t.getHours()).padStart(2, "0") + ":" + String(t.getMinutes()).padStart(2, "0")
            + ":" + String(t.getSeconds()).padStart(2, "0") + "." + String(t.getMilliseconds()).padStart(3, "0");
  var div = document.createElement("div");
  div.className = cls;
  div.innerHTML = '<span class="t">' + stamp + '</span> ' + text.replace(/&/g, "&amp;").replace(/</g, "&lt;");
  box.appendChild(div);
  while (box.childNodes.length > state.logMax) box.removeChild(box.firstChild);
  if ($("logAuto").checked) box.scrollTop = box.scrollHeight;
}

function setPill(id, cls, text) {
  var el = $(id);
  el.className = "pill" + (cls ? " " + cls : "");
  el.innerHTML = '<span class="dot"></span>' + text;
}

/* ---------------------------------------------------------------- 字节编辑器 */
function touch(recrc) {
  if (recrc !== false && $("autoCrc").checked) fixCrc(state.bytes);
  renderGrid(); renderFields(); renderPills();
}

function renderPills() {
  setPill("pillLen", "ok", "长度 <b>" + state.bytes.length + " B</b>");
  var ok = crcOk(state.bytes);
  setPill("pillCrc", ok ? "ok" : "err", "CRC <b>" + (ok ? "OK" : "坏") + "</b>");
}

function byteClass(i) {
  var n = state.bytes.length;
  if (i < 2) return "head";
  if (i === 2) return "mode";
  if (i >= n - 2) return "crc";
  return "";
}

function renderGrid() {
  var b = state.bytes, n = b.length, html = [], row, i, idx, ch;
  html.push('<thead><tr><th>偏移</th>');
  for (i = 0; i < 16; i++) html.push('<th>' + hex2(i) + '</th>');
  html.push('<th style="width:120px;text-align:left">ASCII</th></tr></thead><tbody>');
  for (row = 0; row * 16 < n; row++) {
    var cells = [], ascii = "";
    for (i = 0; i < 16; i++) {
      idx = row * 16 + i;
      if (idx >= n) { cells.push('<td></td>'); ascii += " "; continue; }
      ch = b[idx] >= 32 && b[idx] < 127 ? String.fromCharCode(b[idx]) : ".";
      ascii += ch;
      cells.push('<td class="cell ' + byteClass(idx) + (idx === state.sel ? ' sel' : '') + '">'
        + '<input data-i="' + idx + '" maxlength="2" value="' + hex2(b[idx]) + '"></td>');
    }
    html.push('<tr><td class="off">' + hex2(row * 16) + '</td>' + cells.join("")
      + '<td class="ascii">' + ascii.replace(/ /g, "&nbsp;") + '</td></tr>');
  }
  html.push("</tbody>");
  $("grid").innerHTML = html.join("");
  Array.prototype.forEach.call($("grid").querySelectorAll("input"), function (inp) {
    inp.addEventListener("focus", function () { state.sel = +inp.dataset.i; renderGrid(); });
    inp.addEventListener("change", function () {
      var v = parseInt(inp.value, 16);
      if (isNaN(v)) { renderGrid(); return; }
      state.bytes[+inp.dataset.i] = v & 0xFF;
      touch(true);
    });
    inp.addEventListener("keydown", function (e) {
      if (e.key === "Enter") inp.blur();
    });
  });
}

var FIELD_LABELS = { yaw: "偏航角", yaw_vel: "偏航角速度", yaw_acc: "偏航角加速度",
                     pitch: "俯仰角", pitch_vel: "俯仰速度", pitch_acc: "俯仰加速度",
                     "q.w": "四元数 w", "q.x": "四元数 x", "q.y": "四元数 y", "q.z": "四元数 z",
                     bullet_speed: "弹速 m/s", bullet_count: "累计弹数", mode: "模式",
                     head: "帧头", crc16: "CRC", "尾部字节": "尾部（未被 CRC 覆盖之外的字节）" };

function renderFields() {
  var rows = describe(state.bytes), html = [], i, r, val;
  for (i = 0; i < rows.length; i++) {
    r = rows[i];
    var label = FIELD_LABELS[r.name] || r.name;
    if (r.kind === "navmode") {
      html.push('<tr><td class="n">mode</td><td><select data-off="2" data-kind="navmode">'
        + [0, 1, 2].map(function (m) {
            return '<option value="' + m + '"' + (m === r.val ? " selected" : "") + '>'
                 + m + " " + (NAV_MODES[m] || "") + '</option>';
          }).join("") + '</select></td><td class="u">u8</td></tr>');
      continue;
    }
    if (r.kind === "mode") {
      html.push('<tr><td class="n">mode</td><td><select data-off="2" data-kind="mode">'
        + [0, 1, 2, 3].map(function (m) {
            return '<option value="' + m + '"' + (m === r.val ? " selected" : "") + '>' + m
                 + (m === 0 ? " 不控制" : m === 1 ? " 控云台" : m === 2 ? " 控云台+开火" : " 打符") + '</option>';
          }).join("") + '</select></td><td class="u">u8</td></tr>');
      continue;
    }
    if (r.kind === "head" || r.kind === "crc" || r.kind === "raw") {
      html.push('<tr><td class="n">' + r.name + '</td><td class="mono">' + r.val + '</td>'
        + '<td class="u">' + (r.unit || "") + '</td></tr>');
      continue;
    }
    val = (r.kind === "u16") ? r.val : (+r.val).toFixed(6);
    html.push('<tr><td class="n" title="' + label + '">' + r.name + '</td>'
      + '<td><input type="number" step="0.01" data-off="' + r.off + '" data-kind="' + r.kind + '" value="' + val + '"></td>'
      + '<td class="u">' + (r.kind === "f32" ? (r.deg ? (+r.val * 57.29578).toFixed(2) + "°" : "f32@" + r.off) : "") + '</td></tr>');
  }
  $("fields").innerHTML = html.join("");
  Array.prototype.forEach.call($("fields").querySelectorAll("input,select"), function (el) {
    el.addEventListener("change", function () {
      var off = +el.dataset.off, kind = el.dataset.kind, v = parseFloat(el.value);
      if (kind === "mode" || kind === "navmode") { state.bytes[2] = (+el.value) & 0xFF; }
      else if (isNaN(v)) { renderFields(); return; }
      else if (kind === "u16") { new DataView(state.bytes.buffer).setUint16(off, Math.round(v) & 0xFFFF, true); }
      else { f32set(state.bytes, off, v); }
      touch(true);
    });
  });
  var names = rows.filter(function (x) { return x.kind === "f32"; }).map(function (x) { return x.name; }).join(" · ");
  var mode0 = isNavHead(state.bytes) ? "按导航 13 B（'S','N'）解码：" :
      state.bytes.length === DOWN_LEN ? "按云台下行 29 B 解码：" :
      state.bytes.length === UP_LEN ? "按上报 43 B 解码：" :
      "非标准长度（" + state.bytes.length + " B），按 f32 铺：";
  $("structHint").textContent = mode0 + names + (crcOk(state.bytes) ? "" : "（CRC 现在不对，改完值会自动重算）");
}

function parseHexInput(text) {
  var clean = text.replace(/0x/gi, " ").replace(/[^0-9a-fA-F]/g, " ").trim();
  var parts = clean.split(/\s+/).filter(Boolean), out = [];
  for (var i = 0; i < parts.length; i++) {
    if (parts[i].length > 2) {                    // 允许 "535001" 这种连写
      for (var j = 0; j < parts[i].length; j += 2) out.push(parseInt(parts[i].substr(j, 2), 16));
    } else out.push(parseInt(parts[i], 16));
  }
  return out.filter(function (v) { return v >= 0 && v <= 255; });
}

/* ---------------------------------------------------------------- 串口 */
if (!("serial" in navigator)) {
  $("serialWarn").innerHTML = '<div class="warnbox">当前浏览器没有 <b>Web Serial</b>：'
    + '请用 Chrome / Edge 打开，且页面在 https、localhost 或 file:// 下运行。</div>';
}

var upParser = new Parser(UP_LEN, decodeUpFrame);
var navParser = new Parser(NAV_LEN, decodeNavFrame, NAV_HEAD);
var upCount = 0, upBad = 0, upT0 = 0;

function onSerialChunk(u8) {
  if ($("logHexAll").checked) logLine("rx", "RX " + u8.length + "B: " + hexBytes(u8));
  upT0 = upT0 || performance.now();
  var frames = upParser.feed(u8);
  for (var i = 0; i < frames.length; i++) showUp(frames[i]);
  var navs = navParser.feed(u8);
  for (var k = 0; k < navs.length; k++) {
    logLine("rx", "NAV#" + (navParser.n || 0) + " mode=" + navs[k].mode_str
      + " vx=" + navs[k].vx.toFixed(3) + " m/s wz=" + navs[k].wz.toFixed(3) + " rad/s");
  }
}
var lastRGB = 0;

function showUp(f) {
  upCount++;
  var hz = 0, dt = (performance.now() - (upT0 || performance.now())) / 1000;
  if (dt > 0.5) hz = upCount / dt;
  var el = $("lastUp");
  el.innerHTML =
      '<div>mode</div><div>' + f.mode + " · " + f.mode_str + '</div>'
    + '<div>yaw / pitch</div><div class="mono">' + f.yaw.toFixed(4) + " rad / " + f.pitch.toFixed(4) + " rad"
    + ' <span style="color:var(--dim)">(' + (f.yaw * 57.29578).toFixed(2) + "° / " + (f.pitch * 57.29578).toFixed(2) + '°)</span></div>'
    + '<div>yaw_vel / pitch_vel</div><div class="mono">' + f.yaw_vel.toFixed(3) + " / " + f.pitch_vel.toFixed(3) + '</div>'
    + '<div>弹速 / 弹数</div><div class="mono">' + f.bullet_speed.toFixed(2) + " m/s / " + f.bullet_count + '</div>'
    + '<div>|q|</div><div class="mono">' + f.q_norm.toFixed(5) + (Math.abs(f.q_norm - 1) > 0.01 ? ' <span style="color:#ffa8a8">≠1</span>' : '') + '</div>'
    + '<div>帧率</div><div class="mono">' + hz.toFixed(2) + ' Hz · 共 ' + upCount + ' 帧 · 坏帧滑动 ' + upParser.bad + ' 次</div>';
  if (upCount % 10 === 1) {
    logLine("rx", "UP#" + upCount + " mode=" + f.mode_str + " yaw=" + (f.yaw * 57.29578).toFixed(2)
      + "° pitch=" + (f.pitch * 57.29578).toFixed(2) + "° v=" + f.bullet_speed.toFixed(2)
      + " n=" + f.bullet_count + " |q|=" + f.q_norm.toFixed(5));
  }
}

async function connectSerial() {
  if (!("serial" in navigator)) return;
  try {
    var port = await navigator.serial.requestPort();
    await port.open({ baudRate: +$("baud").value, dataBits: 8, stopBits: 1, parity: "none", flowControl: "none" });
    state.serial = port;
    upParser = new Parser(UP_LEN, decodeUpFrame); upCount = 0; upT0 = 0;
    setPill("pillSerial", "ok", "串口 <b>" + $("baud").value + "</b>");
    $("btnSerial").textContent = "断开";
    logLine("nav", "串口已打开 @ " + $("baud").value + " 8N1（下行帧 " + state.bytes.length + " B）");
    readLoop(port);
  } catch (e) {
    logLine("bad", "打开串口失败：" + e.message + "（串口被占用？先停 sentry_noros）");
    setPill("pillSerial", "err", "串口 <b>失败</b>");
  }
}

async function readLoop(port) {
  while (port && port.readable) {
    var reader;
    try { reader = port.readable.getReader(); } catch (e) { break; }
    state.reader = reader;
    try {
      while (true) {
        var res = await reader.read();
        if (res.done) break;
        if (res.value) onSerialChunk(res.value);
      }
    } catch (e) {
      logLine("bad", "串口读失败：" + e.message);
    } finally {
      try { reader.releaseLock(); } catch (_) {}
      state.reader = null;
    }
  }
}

async function disconnectSerial() {
  stopLoop();
  try { if (state.reader) await state.reader.cancel(); } catch (_) {}
  try { if (state.serial) await state.serial.close(); } catch (_) {}
  state.serial = null;
  setPill("pillSerial", "", "串口 <b>未连接</b>");
  $("btnSerial").textContent = "连接";
  logLine("nav", "串口已断开");
}

async function sendOnce() {
  if (!state.serial || !state.serial.writable) { logLine("bad", "串口没连上，发不了"); return false; }
  var w = state.serial.writable.getWriter();
  try {
    await w.write(state.bytes.slice());
    if ($("logHexAll").checked) logLine("tx", "TX " + state.bytes.length + "B: " + hexBytes(state.bytes));
    return true;
  } catch (e) {
    logLine("bad", "写串口失败：" + e.message);
    return false;
  } finally {
    try { w.releaseLock(); } catch (_) {}
  }
}

function stopLoop() {
  if (state.loopTimer) { clearInterval(state.loopTimer); state.loopTimer = 0; $("btnSendLoop").textContent = "持续发送"; }
}

/* ---------------------------------------------------------------- WS 嗅探 */
var HEADER_COLS = ["topic", "sub", "count", "hz", "payload", "bytes", "json"];

function wsConnect() {
  var url = $("wsUrl").value.trim();
  try { state.ws = new WebSocket(url, "foxglove.websocket.v1"); }
  catch (e) { logLine("bad", "WS 地址无效：" + e.message); return; }
  state.ws.binaryType = "arraybuffer";
  state.subs = {}; state.rows = {}; state.counts = {}; state.wsT0 = performance.now();
  $("wsTable").querySelector("tbody").innerHTML = "";
  setPill("pillWs", "warn", "WS <b>连接中</b>");

  state.ws.onopen = function () {
    setPill("pillWs", "ok", "WS <b>已连接</b>");
    $("btnWsAll").disabled = false;
    $("btnWs").textContent = "断开";
    $("wsInfo").textContent = "等待 advertise…";
    logLine("nav", "WS 已连接 " + url);
  };
  state.ws.onclose = function () {
    setPill("pillWs", "", "WS <b>未连接</b>");
    $("btnWsAll").disabled = true;
    $("btnWs").textContent = "连接";
    logLine("nav", "WS 已断开");
  };
  state.ws.onerror = function () { logLine("bad", "WS 出错（服务没起？端口不对？见 _run/ws_port）"); };
  state.ws.onmessage = function (ev) {
    if (typeof ev.data === "string") onWsText(ev.data);
    else onWsBinary(new Uint8Array(ev.data));
  };
}

function onWsText(text) {
  var msg;
  try { msg = JSON.parse(text); } catch (e) { return; }
  if (msg.op === "advertise") {
    var chans = msg.channels || [];
    $("wsInfo").textContent = "通道 " + chans.length + " 个（点「订阅全部通道」）";
    state.channels = chans;
    logLine("nav", "advertise：" + chans.length + " 通道");
  } else if (msg.op === "status") {
    /* 心跳，忽略 */
  } else if (msg.op === "serviceCallResponse" || msg.op === "advertiseServices") {
    logLine("nav", "WS op=" + msg.op);
  }
}

function subscribeAll() {
  if (!state.ws || state.ws.readyState !== 1) return;
  var subs = [], i = 1;
  state.subs = {};
  (state.channels || []).forEach(function (ch) {
    state.subs[i] = ch.topic;
    subs.push({ id: i, channelId: ch.id });
    i++;
  });
  state.ws.send(JSON.stringify({ op: "subscribe", subscriptions: subs }));
  logLine("nav", "订阅 " + subs.length + " 路（订阅 id ≠ 通道 id，注意区分）");
}

var lastDraw = 0;
function onWsBinary(u8) {
  if (u8.length < 13) return;
  var dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
  var sub = dv.getUint32(1, true);
  var ts = dv.getBigUint64(5, true);
  var payloadBytes = u8.length - 13;
  var text = new TextDecoder().decode(u8.subarray(13));
  var key = String(sub);

  state.counts[key] = (state.counts[key] || 0) + 1;
  if (!state.rows[key]) {
    state.rows[key] = { topic: state.subs[sub] || ("sub#" + sub), n: 0, lastTs: ts, json: "", hex: "" };
    var tr = document.createElement("tr");
    tr.dataset.key = key;
    tr.innerHTML = '<td class="tp"></td><td class="num">' + sub + '</td><td class="num c">0</td>'
      + '<td class="num hz">—</td><td class="num pl">0</td><td class="hx"></td><td class="js mono"></td>';
    $("wsTable").querySelector("tbody").appendChild(tr);
  }
  var row = state.rows[key];
  row.n++;
  if (performance.now() - lastDraw > 400) { drawWsRows(); lastDraw = performance.now(); }
  if (row.n % 20 === 1) {
    var preview = text.length > 120 ? text.slice(0, 120) + "…" : text;
    logLine("rx", "WS " + (state.subs[sub] || sub) + " sub=" + sub + " " + payloadBytes + "B " + preview);
  }
}

function drawWsRows() {
  if ($("wsPause").checked) return;
  var dt = (performance.now() - (state.wsT0 || performance.now())) / 1000;
  Object.keys(state.rows).forEach(function (k) {
    var r = state.rows[k], tr = $("wsTable").querySelector('tr[data-key="' + k + '"]');
    if (!tr) return;
    tr.querySelector(".tp").textContent = r.topic;
    tr.querySelector(".c").textContent = r.n;
    tr.querySelector(".hz").textContent = dt > 1 ? (r.n / dt).toFixed(1) : "—";
    tr.querySelector(".pl").textContent = r.payloadBytes || 0;
    tr.querySelector(".hx").textContent = r.hex || "";
    tr.querySelector(".js").textContent = r.json || "";
  });
}

/* ---------------------------------------------------------------- 事件绑定 */
document.addEventListener("DOMContentLoaded", function () {
  renderGrid(); renderFields(); renderPills();

  $("btnSerial").addEventListener("click", function () {
    if (state.serial) disconnectSerial(); else connectSerial();
  });
  $("btnSendOnce").addEventListener("click", function () { sendOnce(); });
  $("btnSendLoop").addEventListener("click", async function () {
    if (state.loopTimer) { stopLoop(); return; }
    var ms = Math.max(1, +$("period").value || 50);
    var ok = await sendOnce();
    if (!ok) return;
    $("btnSendLoop").textContent = "停止发送";
    state.loopTimer = setInterval(function () { sendOnce(); }, ms);
    logLine("nav", "开始周期发送：" + state.bytes.length + " B / " + ms + " ms");
  });

  $("autoCrc").addEventListener("change", function () { touch(true); });
  $("btnCrc").addEventListener("click", function () { fixCrc(state.bytes); touch(false); });
  $("btnClear").addEventListener("click", function () {
    state.bytes = new Uint8Array([]); state.sel = -1; touch(false);
  });
  $("tplDown").addEventListener("click", function () {
    state.bytes = makeDown(1, 0, 0, 0, -0.2, 0, 0); state.sel = -1; touch(false);
    logLine("nav", "载入下行 29 B 模板");
  });
  $("tplNav").addEventListener("click", function () {
    state.bytes = makeNav(1, 0.40, 0.00); state.sel = -1; touch(false);
    logLine("nav", "载入导航 13 B 模板（'S','N' + mode + vx + wz + CRC）");
  });
  $("tplUp").addEventListener("click", function () {
    state.bytes = makeUp(1, [1, 0, 0, 0], 0, 0, 0, 0, 22, 0); state.sel = -1; touch(false);
    logLine("nav", "载入上行 43 B 模板");
  });

  function addBytes(at) {
    var add = parseHexInput($("addHex").value);
    if (!add.length) { logLine("bad", "没有可加的字节（先在输入框写 01 02）"); return; }
    var b = state.bytes, crcAt = Math.max(0, b.length - 2);
    var pos = (at === "sel" && state.sel >= 0 && state.sel < crcAt) ? state.sel + 1 : crcAt;
    var out = new Uint8Array(b.length + add.length);
    out.set(b.subarray(0, pos), 0);
    out.set(add, pos);
    out.set(b.subarray(pos), pos + add.length);
    state.bytes = out;
    state.sel = pos + add.length - 1;
    touch(true);
    logLine("nav", "加 " + add.length + " B 到偏移 " + pos + "：" + add.map(hex2).join(" ")
      + " → 现在 " + state.bytes.length + " B");
  }
  $("btnAppend").addEventListener("click", function () { addBytes("crc"); });
  $("btnInsert").addEventListener("click", function () { addBytes("sel"); });
  $("btnDel").addEventListener("click", function () {
    if (state.sel < 0 || state.sel >= state.bytes.length) { logLine("bad", "先点一个字节选中它"); return; }
    var b = state.bytes, i = state.sel, out = new Uint8Array(b.length - 1);
    out.set(b.subarray(0, i), 0); out.set(b.subarray(i + 1), i);
    state.bytes = out; state.sel = Math.min(i, out.length - 1); touch(true);
    logLine("nav", "删除偏移 " + i + " → 现在 " + out.length + " B");
  });
  $("btnPaste").addEventListener("click", function () {
    var v = parseHexInput($("pasteHex").value);
    if (!v.length) { logLine("bad", "粘贴框是空的"); return; }
    state.bytes = new Uint8Array(v); state.sel = -1; touch(false);
    logLine("nav", "载入 " + v.length + " B：" + (crcOk(state.bytes) ? "CRC OK" : "CRC 不对"));
  });

  $("btnWs").addEventListener("click", function () {
    if (state.ws && state.ws.readyState <= 1) { state.ws.close(); state.ws = null; }
    else wsConnect();
  });
  $("btnWsAll").addEventListener("click", subscribeAll);
  $("btnLogClear").addEventListener("click", function () { $("log").innerHTML = ""; });

  /* 表格每 400ms 刷新一次，把 row 里最新的 json/hex 画上去 */
  setInterval(function () {
    Object.keys(state.rows).forEach(function (k) { /* 数据在 onWsBinary 里累积 */ });
    drawWsRows();
  }, 400);
});
