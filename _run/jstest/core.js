
/* ============================================================================
 * 协议内核（纯函数，无 DOM 依赖，方便单独测试）
 * 与 elec_protocol.py / io/gimbal/gimbal.hpp 逐字节一致：
 *   CRC-16/MCRF4XX：反射多项式 0x8408、初值 0xFFFF、无终异或、小端存放
 *   下行 29 B：head[2] 'S','P' | mode u8 | yaw yaw_vel yaw_acc pitch pitch_vel pitch_acc (6×f32) | crc u16
 *   上行 43 B：head[2] | mode u8 | q[4] (w,x,y,z) | yaw yaw_vel pitch pitch_vel bullet_speed (5×f32)
 *              | bullet_count u16 | crc u16
 * ==========================================================================*/

var DOWN_LEN = 29, UP_LEN = 43, HEAD = [0x53, 0x50];
/* 独立的导航帧：'S','N' + mode + vx f32 + wz f32 + crc = 13 B
   （29 B 云台帧一个字都没动，两帧共存于同一条串口，靠帧头分流） */
var NAV_LEN = 13, NAV_HEAD = [0x53, 0x4E];
var NAV_MODES = { 0: "停车", 1: "正常", 2: "急停" };

var CRC_TABLE = (function () {
  var t = new Uint16Array(256), i, j, c;
  for (i = 0; i < 256; i++) {
    c = i;
    for (j = 0; j < 8; j++) c = (c & 1) ? ((c >> 1) ^ 0x8408) : (c >> 1);
    t[i] = c & 0xFFFF;
  }
  return t;
})();

function crc16(bytes, from, to) {
  var crc = 0xFFFF;
  from = from || 0;
  to = (to === undefined) ? bytes.length : to;
  for (var i = from; i < to; i++) crc = ((crc >> 8) ^ CRC_TABLE[(crc ^ bytes[i]) & 0xFF]) & 0xFFFF;
  return crc;
}

function f32get(b, off) {
  return new DataView(b.buffer, b.byteOffset, b.byteLength).getFloat32(off, true);
}
function f32set(b, off, v) {
  new DataView(b.buffer, b.byteOffset, b.byteLength).setFloat32(off, v, true);
}
function u16get(b, off) {
  return new DataView(b.buffer, b.byteOffset, b.byteLength).getUint16(off, true);
}

/* CRC 永远放在最后 2 字节；重算时覆盖 [0, len-2) */
function fixCrc(b) {
  if (b.length < 2) return b;
  var c = crc16(b, 0, b.length - 2);
  b[b.length - 2] = c & 0xFF;
  b[b.length - 1] = (c >> 8) & 0xFF;
  return b;
}
function crcOk(b) {
  if (b.length < 3) return false;
  return crc16(b, 0, b.length - 2) === u16get(b, b.length - 2);
}

function isHead(b) { return b.length >= 2 && b[0] === HEAD[0] && b[1] === HEAD[1]; }

function makeDown(mode, yaw, yawVel, yawAcc, pitch, pitchVel, pitchAcc) {
  var b = new Uint8Array(DOWN_LEN);
  b[0] = HEAD[0]; b[1] = HEAD[1]; b[2] = mode & 0xFF;
  f32set(b, 3, yaw); f32set(b, 7, yawVel); f32set(b, 11, yawAcc);
  f32set(b, 15, pitch); f32set(b, 19, pitchVel); f32set(b, 23, pitchAcc);
  return fixCrc(b);
}

function makeUp(mode, q, yaw, yawVel, pitch, pitchVel, speed, count) {
  var b = new Uint8Array(UP_LEN);
  b[0] = HEAD[0]; b[1] = HEAD[1]; b[2] = mode & 0xFF;
  for (var i = 0; i < 4; i++) f32set(b, 3 + 4 * i, q[i]);
  f32set(b, 19, yaw); f32set(b, 23, yawVel); f32set(b, 27, pitch);
  f32set(b, 31, pitchVel); f32set(b, 35, speed);
  new DataView(b.buffer).setUint16(39, count & 0xFFFF, true);
  return fixCrc(b);
}

var MODE_UP = { 0: "IDLE 空闲", 1: "AUTO_AIM 自瞄", 2: "SMALL_BUFF 小符", 3: "BIG_BUFF 大符" };

function makeNav(mode, vx, wz) {
  var b = new Uint8Array(NAV_LEN);
  b[0] = NAV_HEAD[0]; b[1] = NAV_HEAD[1]; b[2] = mode & 0xFF;
  f32set(b, 3, vx); f32set(b, 7, wz);
  return fixCrc(b);
}
function isNavHead(b) { return b.length >= 2 && b[0] === NAV_HEAD[0] && b[1] === NAV_HEAD[1]; }
function decodeNavFrame(b) {
  return { mode: b[2], mode_str: NAV_MODES[b[2]] || "?", vx: f32get(b, 3), wz: f32get(b, 7) };
}

/* 把一帧解释成 [{off, name, val, unit, kind}]，用于右侧面板。
 * 29 B → 标准下行 6 槽；43 B → 标准上行；其它长度 → 从偏移 3 起按 f32 铺，
 * 剩余不足 4 B 的尾部单列（这就是"加字节"之后的样子）。 */
function describe(b) {
  var out = [], deg = 57.29577951308232, i, off, bodyEnd = b.length - 2;
  if (isNavHead(b)) {                       // 'S','N' → 导航帧，字段完全不同
    out.push({ off: 0, name: "head", val: "SN", unit: "", kind: "head" });
    if (b.length > 2) out.push({ off: 2, name: "mode", val: b[2], unit: "", kind: "navmode" });
    if (b.length >= 7) out.push({ off: 3, name: "vx", val: f32get(b, 3), unit: "m/s", kind: "f32" });
    if (b.length >= 11) out.push({ off: 7, name: "wz", val: f32get(b, 7), unit: "rad/s", kind: "f32" });
    if (b.length >= 2) out.push({ off: b.length - 2, name: "crc16",
      val: hex2(b[b.length - 2]) + " " + hex2(b[b.length - 1]), unit: crcOk(b) ? "OK" : "坏", kind: "crc" });
    return out;
  }
  if (isHead(b)) out.push({ off: 0, name: "head", val: "SP", unit: "", kind: "head" });
  if (b.length > 2) out.push({ off: 2, name: "mode", val: b[2], unit: "", kind: "mode" });

  if (b.length === DOWN_LEN) {
    var nm = ["yaw", "yaw_vel", "yaw_acc", "pitch", "pitch_vel", "pitch_acc"];
    for (i = 0; i < 6; i++) {
      off = 3 + 4 * i;
      out.push({ off: off, name: nm[i], val: f32get(b, off), unit: (i === 0 || i === 3) ? "deg" : "",
                 kind: "f32", deg: (i === 0 || i === 3) });
    }
  } else if (b.length === UP_LEN) {
    var upnm = ["q.w", "q.x", "q.y", "q.z", "yaw", "yaw_vel", "pitch", "pitch_vel", "bullet_speed"];
    for (i = 0; i < 9; i++) {
      off = 3 + 4 * i;
      out.push({ off: off, name: upnm[i], val: f32get(b, off), unit: (upnm[i] === "yaw" || upnm[i] === "pitch") ? "deg" : "",
                 kind: "f32", deg: (upnm[i] === "yaw" || upnm[i] === "pitch") });
    }
    out.push({ off: 39, name: "bullet_count", val: u16get(b, 39), unit: "", kind: "u16" });
  } else {
    var n = 0;
    for (off = 3; off + 4 <= bodyEnd; off += 4) {
      n++;
      out.push({ off: off, name: "自定义 " + n, val: f32get(b, off), unit: "", kind: "f32", custom: true });
    }
    var tailStart = 3 + 4 * n, tail = bodyEnd - tailStart;
    if (tail > 0) {
      var hex = [];
      for (i = tailStart; i < bodyEnd; i++) hex.push(hex2(b[i]));
      out.push({ off: tailStart, name: "尾部字节", val: hex.join(" "), unit: "", kind: "raw" });
    }
  }
  if (b.length >= 2) {
    out.push({ off: b.length - 2, name: "crc16", val: hex2(b[b.length - 2]) + " " + hex2(b[b.length - 1]),
               unit: crcOk(b) ? "OK" : "坏", kind: "crc" });
  }
  return out;
}

function hex2(v) { return (v & 0xFF).toString(16).toUpperCase().padStart(2, "0"); }
function hexBytes(b) {
  var s = [], i;
  for (i = 0; i < b.length; i++) s.push(hex2(b[i]));
  return s.join(" ");
}

/* 字节流 → 帧，自同步：CRC 失败只滑 1 字节重找 'S','P'（与 C++ 的 read_thread 同策略） */
function Parser(len, decode, head) {
  this.buf = [];
  this.len = len;
  this.decode = decode || null;
  this.head = head || HEAD;
  this.bad = 0;
}
Parser.prototype.feed = function (chunk) {
  var out = [], i, frame, got;
  for (i = 0; i < chunk.length; i++) this.buf.push(chunk[i]);
  while (true) {
    var head = -1;
    for (i = 0; i + 1 < this.buf.length; i++) {
      if (this.buf[i] === this.head[0] && this.buf[i + 1] === this.head[1]) { head = i; break; }
    }
    if (head < 0) {
      this.buf = (this.buf.length && this.buf[this.buf.length - 1] === this.head[0]) ? [this.head[0]] : [];
      break;
    }
    if (head) { this.buf.splice(0, head); }
    if (this.buf.length < this.len) break;
    frame = new Uint8Array(this.buf.slice(0, this.len));
    got = crcOk(frame);
    if (!got) { this.bad++; this.buf.splice(0, 1); continue; }
    out.push(this.decode ? this.decode(frame) : frame);
    this.buf.splice(0, this.len);
  }
  if (this.buf.length > 8192) this.buf = this.buf.slice(-this.len);   // 防内存涨
  return out;
};

function decodeUpFrame(b) {
  var q = [f32get(b, 3), f32get(b, 7), f32get(b, 11), f32get(b, 15)];
  return {
    mode: b[2], mode_str: MODE_UP[b[2]] || "?",
    q: q, q_norm: Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]),
    yaw: f32get(b, 19), yaw_vel: f32get(b, 23),
    pitch: f32get(b, 27), pitch_vel: f32get(b, 31),
    bullet_speed: f32get(b, 35), bullet_count: u16get(b, 39)
  };
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = { CRC_TABLE: CRC_TABLE, crc16: crc16, fixCrc: fixCrc, crcOk: crcOk,
                     makeDown: makeDown, makeUp: makeUp, describe: describe, hexBytes: hexBytes,
                     Parser: Parser, decodeUpFrame: decodeUpFrame, DOWN_LEN: DOWN_LEN, UP_LEN: UP_LEN,
                     makeNav: makeNav, decodeNavFrame: decodeNavFrame, NAV_LEN: NAV_LEN,
                     isNavHead: isNavHead };
}
