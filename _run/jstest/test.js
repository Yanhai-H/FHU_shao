const P = require('./core.js');
let fails = 0;
const chk = (c, m) => { console.log((c ? "  [OK] " : "  [!!] ") + m); if (!c) fails++; };

chk(Array.from(P.CRC_TABLE.slice(0, 6)).map(v => v.toString(16).padStart(4, "0")).join(" ")
    === "0000 1189 2312 329b 4624 57ad", "CRC 表头与 tools/crc.cpp 一致");

const d = P.makeDown(2, 0.3, 0.1, 0, -0.1, 0, 0);
chk(d.length === 29 && d[0] === 0x53 && d[1] === 0x50 && d[2] === 2 && P.crcOk(d),
    "云台帧 29 B / SP / mode=2 / CRC 自洽");

const n = P.makeNav(1, 0.45, -0.2);
const dv = new DataView(n.buffer);
chk(n.length === 13 && n[0] === 0x53 && n[1] === 0x4e && n[2] === 1, "导航帧 13 B / SN / mode=1");
chk(Math.abs(dv.getFloat32(3, true) - 0.45) < 1e-6, "vx 偏移 3");
chk(Math.abs(dv.getFloat32(7, true) + 0.2) < 1e-6, "wz 偏移 7");
chk(P.crcOk(n), "导航帧 CRC 自洽");

const dn = P.describe(n).map(r => r.name).join(",");
const dd = P.describe(d).map(r => r.name).join(",");
chk(dn === "head,mode,vx,wz,crc16", "describe 按 SN 分流 → " + dn);
chk(dd.indexOf("head,mode,yaw,yaw_vel,yaw_acc,pitch,pitch_vel,pitch_acc,crc16") === 0,
    "describe 按 SP 分流 → " + dd);

const up = P.makeUp(1, [1, 0, 0, 0], 0.2, 0.3, -0.02, 0, 22, 12);
chk(up.length === 43 && P.crcOk(up), "上报帧 43 B 且 CRC 自洽");
const fu = P.decodeUpFrame(up);
chk(Math.abs(fu.q_norm - 1) < 1e-6 && Math.abs(fu.bullet_speed - 22) < 1e-6 && fu.bullet_count === 12,
    "上报帧解码正确");

const parser = new P.Parser(P.NAV_LEN, P.decodeNavFrame, [0x53, 0x4e]);
const got = parser.feed(new Uint8Array([0, 0x11, 0x22].concat(Array.from(n), Array.from(n.slice(0, 5)))));
chk(got.length === 1 && Math.abs(got[0].vx - 0.45) < 1e-6, "半包+垃圾能重同步");

const bad = Uint8Array.from(n); bad[2] = 7;
chk(new P.Parser(P.NAV_LEN, P.decodeNavFrame, [0x53, 0x4e]).feed(bad).length === 0,
    "坏 CRC 导航帧被丢弃");

console.log(fails ? "失败 " + fails + " 项" : "全部通过");
process.exit(fails ? 1 : 0);
