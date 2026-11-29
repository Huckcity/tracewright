// Runs the router off the main thread. Messages: {board, pro, opts} → {ok, board, svg, stats} | {ok:false, error}
let wasm = null;
async function load() {
  if (wasm) return wasm;
  const res = await fetch("tracewright.wasm");
  const { instance } = await WebAssembly.instantiateStreaming(res, { env: { tw_now: () => performance.now() } });
  wasm = instance.exports;
  return wasm;
}
const enc = new TextEncoder();
function put(w, s) {
  if (!s) return [0, 0];
  const b = enc.encode(s);
  const p = w.tw_alloc(b.length);
  new Uint8Array(w.memory.buffer, p, b.length).set(b);
  return [p, b.length];
}
self.onmessage = async (e) => {
  try {
    const w = await load();
    const { board, pro, opts } = e.data;
    const [bp, bl] = put(w, board);
    const [pp, pl] = put(w, pro || "");
    const [op, ol] = put(w, JSON.stringify(opts || {}));
    w.tw_route(bp, bl, pp, pl, op, ol);
    const out = new TextDecoder().decode(new Uint8Array(w.memory.buffer, w.tw_result_ptr(), w.tw_result_len()));
    self.postMessage(JSON.parse(out));
    // Fresh instance next time: wasm memory only grows.
    wasm = null;
  } catch (err) {
    self.postMessage({ ok: false, error: String(err && err.message || err) });
  }
};
