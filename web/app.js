const $ = (s) => document.querySelector(s);
const drop = $("#drop"), fileIn = $("#file");
let busy = false;

const BENCH = [
  { n: "StickHub", k: "2 layers · dense, both sides", before: 128, after: 0 },
  { n: "kit-dev-coldfire", k: "4 layers · 209 nets", before: 478, after: 0 },
  { n: "CM5 Minima", k: "6 layers", before: 208, after: 0 },
  { n: "interf_u", k: "2 layers · 110 nets", before: 164, after: 0 },
];
$("#bench-cards").innerHTML = BENCH.map((b) => `<div class="card"><div class="n">${b.n}</div><div class="k">${b.k}</div><div class="v ${b.after === 0 ? "ok" : ""}">${b.before} → ${b.after}</div><div class="k">unconnected · 0 DRC violations</div></div>`).join("");

function setBusy(on, name) {
  busy = on;
  drop.querySelector(".drop-idle").hidden = on;
  drop.querySelector(".drop-busy").hidden = !on;
  if (on) {
    $("#busy-name").textContent = name;
    const t0 = performance.now();
    const tick = () => { if (!busy) return; $("#busy-clock").textContent = ((performance.now() - t0) / 1000).toFixed(1) + " s"; requestAnimationFrame(tick); };
    tick();
  }
}

async function readFiles(files) {
  let board = null, pro = null, name = "board";
  for (const f of files) {
    if (f.name.endsWith(".kicad_pcb")) { board = await f.text(); name = f.name.replace(/\.kicad_pcb$/, ""); }
    else if (f.name.endsWith(".kicad_pro")) pro = await f.text();
  }
  if (!board) { alert("Please choose a .kicad_pcb file (and optionally its .kicad_pro)."); return; }
  route(board, pro, name);
}

function route(board, pro, name) {
  if (busy) return;
  setBusy(true, name);
  const opts = { time: +$("#opt-time").value, zones: $("#opt-zones").value, via_cost: +$("#opt-via").value, rip_up: $("#opt-rip").checked };
  const w = new Worker("worker.js");
  w.onmessage = (e) => { w.terminate(); setBusy(false); show(e.data, name); };
  w.onerror = (e) => { w.terminate(); setBusy(false); show({ ok: false, error: e.message || "worker failed" }, name); };
  w.postMessage({ board, pro, opts });
}

function show(r, name) {
  const box = $("#result");
  box.hidden = false;
  if (!r.ok) {
    $("#r-title").textContent = "Could not route " + name;
    $("#r-stats").textContent = r.error;
    $("#preview").innerHTML = "";
    $("#download").hidden = true;
    return;
  }
  const s = r.stats;
  const pct = s.connections_total ? (100 * s.connections_routed / s.connections_total) : 100;
  $("#r-title").textContent = s.connections_total === 0 ? "Nothing to route" : `${s.connections_routed} of ${s.connections_total} connections routed (${pct.toFixed(1)}%)`;
  $("#r-stats").textContent = `${s.vias} vias · ${Math.round(s.track_length_mm)} mm of track · ${s.seconds.toFixed(1)} s · ${s.grid[2]} layers at ${s.pitch} mm`;
  $("#preview").innerHTML = r.svg;
  const blob = new Blob([r.board], { type: "application/octet-stream" });
  const a = $("#download");
  a.hidden = false;
  a.href = URL.createObjectURL(blob);
  a.download = name + ".routed.kicad_pcb";
  const un = s.unrouted || [];
  $("#r-unrouted").hidden = un.length === 0;
  $("#r-list").innerHTML = un.map((u) => `<li>${u.replace(/[<>&]/g, "")}</li>`).join("");
  box.scrollIntoView({ behavior: "smooth", block: "start" });
}

drop.addEventListener("dragover", (e) => { e.preventDefault(); drop.classList.add("over"); });
drop.addEventListener("dragleave", () => drop.classList.remove("over"));
drop.addEventListener("drop", (e) => { e.preventDefault(); drop.classList.remove("over"); readFiles(e.dataTransfer.files); });
drop.addEventListener("keydown", (e) => { if (e.key === "Enter" || e.key === " ") { e.preventDefault(); fileIn.click(); } });
$("#pick").addEventListener("click", () => fileIn.click());
fileIn.addEventListener("change", () => readFiles(fileIn.files));
$("#sample").addEventListener("click", async () => {
  const t = await (await fetch("sample.kicad_pcb")).text();
  route(t, null, "sample");
});
