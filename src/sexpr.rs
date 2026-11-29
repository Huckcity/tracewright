//! A small, fast S-expression reader for KiCad and Specctra files.
//!
//! Lists remember their byte span in the source so writers can splice new
//! items into the original text without disturbing anything they did not
//! understand.

use anyhow::{bail, Result};

#[derive(Clone, Debug, PartialEq)]
pub enum Sx {
    Atom(String),
    Str(String),
    List(Vec<Sx>, Span),
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Span {
    pub start: usize,
    pub end: usize,
}

impl Sx {
    /// The list's head keyword, if this is a list starting with an atom.
    pub fn head(&self) -> Option<&str> {
        match self {
            Sx::List(items, _) => match items.first() {
                Some(Sx::Atom(a)) => Some(a.as_str()),
                _ => None,
            },
            _ => None,
        }
    }
    pub fn items(&self) -> &[Sx] {
        match self {
            Sx::List(items, _) => items,
            _ => &[],
        }
    }
    /// Items after the head keyword.
    pub fn args(&self) -> &[Sx] {
        let it = self.items();
        if it.is_empty() {
            it
        } else {
            &it[1..]
        }
    }
    pub fn span(&self) -> Span {
        match self {
            Sx::List(_, s) => *s,
            _ => Span::default(),
        }
    }
    /// Atom or string text.
    pub fn text(&self) -> Option<&str> {
        match self {
            Sx::Atom(a) | Sx::Str(a) => Some(a.as_str()),
            _ => None,
        }
    }
    pub fn num(&self) -> Option<f64> {
        self.text().and_then(|t| t.parse::<f64>().ok())
    }
    /// First child list with the given head.
    pub fn child(&self, head: &str) -> Option<&Sx> {
        self.items().iter().find(|c| c.head() == Some(head))
    }
    pub fn children<'a>(&'a self, head: &'a str) -> impl Iterator<Item = &'a Sx> + 'a {
        self.items().iter().filter(move |c| c.head() == Some(head))
    }
    /// `(head a b c)` → the numeric args of the first child named `head`.
    pub fn child_nums(&self, head: &str) -> Vec<f64> {
        self.child(head).map(|c| c.args().iter().filter_map(|a| a.num()).collect()).unwrap_or_default()
    }
    pub fn child_num(&self, head: &str) -> Option<f64> {
        self.child(head).and_then(|c| c.args().first()).and_then(|a| a.num())
    }
    /// Text of the first argument of the first child named `head`.
    pub fn child_text(&self, head: &str) -> Option<&str> {
        self.child(head).and_then(|c| c.args().first()).and_then(|a| a.text())
    }
    /// Texts of all arguments of the first child named `head`.
    pub fn child_texts(&self, head: &str) -> Vec<&str> {
        self.child(head).map(|c| c.args().iter().filter_map(|a| a.text()).collect()).unwrap_or_default()
    }
    /// True if a bare atom `flag` appears among the items.
    pub fn has_atom(&self, flag: &str) -> bool {
        self.items().iter().any(|c| matches!(c, Sx::Atom(a) if a == flag))
    }
}

/// Parse a whole file. Returns the top-level expressions.
pub fn parse(src: &str) -> Result<Vec<Sx>> {
    parse_opts(src, false)
}

/// Specctra DSN files allow a configurable string quote character and
/// unquoted names with odd characters; `dsn` relaxes atom rules accordingly.
pub fn parse_opts(src: &str, dsn: bool) -> Result<Vec<Sx>> {
    let b = src.as_bytes();
    let mut i = 0usize;
    let mut stack: Vec<(Vec<Sx>, usize)> = Vec::new();
    let mut top: Vec<Sx> = Vec::new();
    let mut quote = b'"';
    while i < b.len() {
        let c = b[i];
        match c {
            b' ' | b'\t' | b'\r' | b'\n' => i += 1,
            b'(' => {
                stack.push((Vec::new(), i));
                i += 1;
            }
            b')' => {
                let Some((items, start)) = stack.pop() else { bail!("unbalanced ')' at byte {i}") };
                let node = Sx::List(items, Span { start, end: i + 1 });
                // Specctra: (string_quote ") switches the quote character.
                if dsn {
                    if let Sx::List(ref it, _) = node {
                        if it.len() == 2 && matches!(&it[0], Sx::Atom(a) if a == "string_quote") {
                            if let Some(t) = it[1].text() {
                                if let Some(&q) = t.as_bytes().first() {
                                    quote = q;
                                }
                            }
                        }
                    }
                }
                match stack.last_mut() {
                    Some((parent, _)) => parent.push(node),
                    None => top.push(node),
                }
                i += 1;
            }
            _ if c == quote => {
                i += 1;
                let mut s = Vec::new();
                while i < b.len() && b[i] != quote {
                    if b[i] == b'\\' && !dsn && i + 1 < b.len() {
                        i += 1;
                        s.push(match b[i] {
                            b'n' => b'\n',
                            b't' => b'\t',
                            o => o,
                        });
                    } else {
                        s.push(b[i]);
                    }
                    i += 1;
                }
                if i >= b.len() {
                    bail!("unterminated string");
                }
                i += 1;
                let node = Sx::Str(String::from_utf8_lossy(&s).into_owned());
                match stack.last_mut() {
                    Some((parent, _)) => parent.push(node),
                    None => top.push(node),
                }
            }
            _ => {
                let st = i;
                while i < b.len() && !matches!(b[i], b' ' | b'\t' | b'\r' | b'\n' | b'(' | b')') && (b[i] != quote || dsn && i > st) {
                    i += 1;
                }
                let node = Sx::Atom(String::from_utf8_lossy(&b[st..i]).into_owned());
                match stack.last_mut() {
                    Some((parent, _)) => parent.push(node),
                    None => top.push(node),
                }
            }
        }
    }
    if !stack.is_empty() {
        bail!("unbalanced '(' — file truncated?");
    }
    Ok(top)
}

/// Quote a string for a KiCad file.
pub fn kq(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for ch in s.chars() {
        match ch {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// Format a millimetre value the way KiCad does (up to 6 decimals, trimmed).
pub fn fmt_mm(v: f64) -> String {
    let r = (v * 1e6).round() / 1e6;
    let mut s = format!("{r:.6}");
    while s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        s.pop();
    }
    if s == "-0" {
        s = "0".into();
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parses_nested_with_spans() {
        let src = "(a (b 1 2) \"x y\" (c (d \"q\\\"\")))";
        let t = parse(src).unwrap();
        assert_eq!(t.len(), 1);
        let a = &t[0];
        assert_eq!(a.head(), Some("a"));
        assert_eq!(a.child_nums("b"), vec![1.0, 2.0]);
        assert_eq!(a.args()[1].text(), Some("x y"));
        let c = a.child("c").unwrap();
        assert_eq!(&src[c.span().start..c.span().end], "(c (d \"q\\\"\"))");
        assert_eq!(c.child("d").unwrap().args()[0].text(), Some("q\""));
    }
    #[test]
    fn formats_mm() {
        assert_eq!(fmt_mm(1.0), "1");
        assert_eq!(fmt_mm(0.1 + 0.2), "0.3");
        assert_eq!(fmt_mm(-0.0000001), "0");
        assert_eq!(fmt_mm(123.4567891), "123.456789");
    }
}
