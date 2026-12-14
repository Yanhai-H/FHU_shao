const fs = require("fs");
const src = fs.readFileSync(__dirname + "/../debug_console.html", "utf8");
const blocks = [...src.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g)].map(m => m[1]);
const mod = { exports: {} };
new Function("module", "exports", blocks.find(b => b.includes("module.exports")))(mod, mod.exports);
const K = mod.exports;
const van = K.makeCombined(1, 0.350, 0, 0, 0.120, 0, 0, 1, 0.375, 0.479);
const down = K.makeDown(1, 0, 0, 0, -0.2, 0, 0);
const nav = K.makeNav(1, 0.40, 0);
const stream = [...van, ...down, ...nav];
const buf = stream.slice();
let found = -1;
for (let i = 0; i + 1 < buf.length; i++) if (buf[i] === 0x53 && buf[i+1] === 0x4E) { found = i; break; }
console.log("found at", found);
const frame = new Uint8Array(buf.slice(found, found + 13));
console.log("frame", K.hexBytes(frame), "crcOk", K.crcOk(frame));
console.log("nav  ", K.hexBytes(nav), "crcOk", K.crcOk(nav));
// 再检查 Parser 的 head 是否被正确传入
const pn = new K.Parser(K.NAV_LEN, K.decodeNavFrame, K.NAV_HEAD);
console.log("parser head", pn.head, "len", pn.len);
const got = pn.feed(Uint8Array.from(stream));
console.log("feed ->", got.length, "bad", pn.bad, "buffer", pn.buf.length);
