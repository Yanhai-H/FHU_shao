// 从 debug_console.html 里抽出内核 <script>，在 node 里跑自检
const fs = require("fs");
const src = fs.readFileSync(__dirname + "/../debug_console.html", "utf8");
const blocks = [...src.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g)].map(m => m[1]);
const kernel = blocks.find(b => b.includes("module.exports"));
if (!kernel) { console.error("没找到内核 script 块"); process.exit(2); }
const mod = { exports: {} };
new Function("module", "exports", kernel)(mod, mod.exports);
const K = mod.exports;

let fail = 0;
const chk = (c, m) => { console.log((c ? "  [OK] " : "  [!!] ") + m); if (!c) fail++; };
const hex = b => K.hexBytes(b);

console.log("调试台内核自检（含 38 B 合并帧）");
chk(K.DOWN_LEN === 29 && K.UP_LEN === 43 && K.NAV_LEN === 13 && K.VAN_LEN === 38, "四种帧长 29/43/13/38");

const van = K.makeCombined(1, 0.350, 0, 0, 0.120, 0, 0, 1, 0.375, 0.479);
chk(van.length === 38, "合并帧 %d 字节", van.length);
chk(van[0] === 0x53 && van[1] === 0x58, "帧头 53 58");
chk(K.crcOk(van), "CRC 自校验通过");
const py = "53 58 01 33 33 B3 3E 00 00 00 00 00 00 00 00 8F C2 F5 3D 00 00 00 00 00 00 00 00 01 00 00 C0 3E 7D 3F F5 3E 71 6A";
chk(hex(van) === py, "与 C++/Python 生成的字节完全一致");

const d = K.describe(van);
const names = d.map(x => x.name);
chk(names.includes("云台 mode") && names.includes("导航 mode") && names.includes("vx") && names.includes("wz"),
    "describe 按 'S','X' 分流出云台段 + 导航段（" + names.join("/") + "）");
chk(d.find(x => x.name === "vx").val.toFixed(3) === "0.375", "vx 解出 0.375");
chk(d.find(x => x.name === "wz").val.toFixed(3) === "0.479", "wz 解出 0.479");

// 混合流：38 + 29 + 13 用同一个 Parser 家族分流
const down = K.makeDown(1, 0, 0, 0, -0.2, 0, 0);
const nav = K.makeNav(1, 0.40, 0);
const stream = new Uint8Array([...van, ...down, ...nav]);
const pv = new K.Parser(K.VAN_LEN, K.decodeVanFrame, K.VAN_HEAD);
const pd = new K.Parser(K.DOWN_LEN, null, [0x53, 0x50]);
const pn = new K.Parser(K.NAV_LEN, K.decodeNavFrame, K.NAV_HEAD);
chk(pv.feed(stream).length === 1, "38 B 合并帧被认出（1 帧）");
chk(pd.feed(stream).length === 1, "29 B 云台帧被认出（1 帧）");
chk(pn.feed(stream).length === 1, "13 B 导航帧被认出（1 帧）");

// 改坏一个字节必须被拒
const bad = Uint8Array.from(van); bad[30] ^= 0xFF;
const pb = new K.Parser(K.VAN_LEN, K.decodeVanFrame, K.VAN_HEAD);
chk(pb.feed(bad).length === 0 && pb.bad === 1, "坏 CRC 被拒并滑动重同步");

console.log(fail ? ("失败 " + fail + " 项") : "全部通过");
process.exit(fail ? 1 : 0);
