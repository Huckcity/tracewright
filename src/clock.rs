//! Wall clock that also works in the browser (std's `Instant` panics on
//! wasm32-unknown-unknown; there the host supplies `tw_now` in ms).

use std::ops::Sub;

#[derive(Clone, Copy, Debug)]
pub struct Instant(f64);

#[derive(Clone, Copy, Debug)]
pub struct Dur(f64);

impl Dur {
    pub fn as_secs_f64(self) -> f64 {
        self.0
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn secs() -> f64 {
    use std::sync::OnceLock;
    static START: OnceLock<std::time::Instant> = OnceLock::new();
    START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64()
}

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "env")]
extern "C" {
    fn tw_now() -> f64;
}

#[cfg(target_arch = "wasm32")]
fn secs() -> f64 {
    unsafe { tw_now() / 1000.0 }
}

impl Instant {
    pub fn now() -> Instant {
        Instant(secs())
    }
    pub fn elapsed(&self) -> Dur {
        Dur(secs() - self.0)
    }
}

impl Sub for Instant {
    type Output = Dur;
    fn sub(self, o: Instant) -> Dur {
        Dur(self.0 - o.0)
    }
}
