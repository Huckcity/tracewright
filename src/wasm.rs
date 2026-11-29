//! Browser entry points (plain C ABI, no wasm-bindgen).
//!
//! The host copies the board text (and optional .kicad_pro JSON and an
//! options JSON) into memory obtained from `tw_alloc`, calls `tw_route`, then
//! reads a JSON result from `tw_result_ptr`/`tw_result_len`:
//! `{"ok":true,"board":"...","svg":"...","stats":{...}}` or `{"ok":false,"error":"..."}`.

use std::cell::RefCell;

use crate::router::{Params, ZoneMode};
use crate::{kicad, svg};

thread_local! {
    static RESULT: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

#[no_mangle]
pub extern "C" fn tw_alloc(n: usize) -> *mut u8 {
    let mut v = Vec::<u8>::with_capacity(n.max(1));
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// # Safety
/// `p` must come from `tw_alloc(n)` with the same `n`.
#[no_mangle]
pub unsafe extern "C" fn tw_free(p: *mut u8, n: usize) {
    drop(Vec::from_raw_parts(p, 0, n.max(1)));
}

#[no_mangle]
pub extern "C" fn tw_result_ptr() -> *const u8 {
    RESULT.with(|r| r.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn tw_result_len() -> usize {
    RESULT.with(|r| r.borrow().len())
}

unsafe fn text<'a>(p: *const u8, n: usize) -> &'a str {
    if n == 0 {
        return "";
    }
    std::str::from_utf8(std::slice::from_raw_parts(p, n)).unwrap_or("")
}

fn run(board: &str, pro: &str, opts: &str) -> Result<serde_json::Value, String> {
    let o: serde_json::Value = if opts.is_empty() { serde_json::json!({}) } else { serde_json::from_str(opts).map_err(|e| e.to_string())? };
    let rip = o["rip_up"].as_bool().unwrap_or(false);
    let board = if rip { kicad::strip_routing(board).map_err(|e| e.to_string())? } else { board.to_string() };
    let (b, f) = kicad::load_str(&board, if pro.is_empty() { None } else { Some(pro) }).map_err(|e| format!("{e:#}"))?;
    let mut p = Params { time_limit: o["time"].as_f64().unwrap_or(120.0), threads: 1, ..Default::default() };
    if let Some(v) = o["via_cost"].as_f64() {
        p.via_cost = v;
    }
    p.zones = match o["zones"].as_str() {
        Some("ignore") => ZoneMode::Ignore,
        Some("skip") => ZoneMode::Skip,
        _ => ZoneMode::Auto,
    };
    let r = crate::route(&b, p);
    let out = kicad::write_routed(&f, &b, &r.tracks, &r.vias).map_err(|e| e.to_string())?;
    let preview = svg::render(&b, &r.tracks, &r.vias, &r.unrouted_lines);
    Ok(serde_json::json!({"ok": true, "board": out, "svg": preview, "stats": r.stats, "warnings": b.warnings}))
}

/// # Safety
/// Pointers must reference `*_len` readable bytes (or be null with len 0).
#[no_mangle]
pub unsafe extern "C" fn tw_route(board: *const u8, board_len: usize, pro: *const u8, pro_len: usize, opts: *const u8, opts_len: usize) -> u32 {
    let res = std::panic::catch_unwind(|| run(text(board, board_len), text(pro, pro_len), text(opts, opts_len)));
    let (code, v) = match res {
        Ok(Ok(v)) => (0, v),
        Ok(Err(e)) => (1, serde_json::json!({"ok": false, "error": e})),
        Err(_) => (2, serde_json::json!({"ok": false, "error": "internal error while routing"})),
    };
    let bytes = serde_json::to_vec(&v).unwrap_or_default();
    RESULT.with(|r| *r.borrow_mut() = bytes);
    code
}
