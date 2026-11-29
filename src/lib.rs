#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity)]
//! tracewright — an open-source PCB autorouter.
pub mod api;
pub mod board;
pub mod drc;
pub mod dsn;
pub mod geom;
pub mod grid;
pub mod kicad;
pub mod post;
pub mod router;
pub mod sexpr;
pub mod svg;

pub use api::{route, Routed};
