// Smoke test of the wasm build under Node: node web/node-test.mjs <wasm> <board.kicad_pcb>
import { readFileSync } from "node:fs";
const [wasmPath, boardPath] = process.argv.slice(2);
const { instance } = await WebAssembly.instantiate(readFileSync(wasmPath), { env: { tw_now: () => performance.now() } });
const w = instance.exports;
const enc = new TextEncoder();
function put(s) {
  const b = enc.encode(s);
  const p = w.tw_alloc(b.length);
  new Uint8Array(w.memory.buffer, p, b.length).set(b);
  return [p, b.length];
}
const [bp, bl] = put(readFileSync(boardPath, "utf8"));
const [op, ol] = put(JSON.stringify({ time: 60 }));
const t0 = performance.now();
const code = w.tw_route(bp, bl, 0, 0, op, ol);
const res = JSON.parse(new TextDecoder().decode(new Uint8Array(w.memory.buffer, w.tw_result_ptr(), w.tw_result_len())));
console.log("code", code, "ok", res.ok, res.error ?? "", "routed", res.stats?.connections_routed, "/", res.stats?.connections_total, "vias", res.stats?.vias, "svg bytes", res.svg?.length, "board bytes", res.board?.length, "ms", Math.round(performance.now() - t0));
