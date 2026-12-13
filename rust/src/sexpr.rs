//! Minimal s-expression reader for KiCad files (port of kopt/sexpr.py).

#[derive(Clone, Debug, PartialEq)]
pub enum S {
    Atom(String),
    Str(String),
    List(Vec<S>),
}

impl S {
    pub fn head(&self) -> Option<&str> {
        match self {
            S::List(v) => match v.first() {
                Some(S::Atom(a)) => Some(a),
                Some(S::Str(a)) => Some(a),
                _ => None,
            },
            _ => None,
        }
    }
    pub fn text(&self) -> Option<&str> {
        match self {
            S::Atom(a) | S::Str(a) => Some(a),
            _ => None,
        }
    }
    pub fn items(&self) -> &[S] {
        match self {
            S::List(v) => v,
            _ => &[],
        }
    }
    pub fn find(&self, key: &str) -> Option<&S> {
        self.items().iter().find(|c| c.head() == Some(key))
    }
    pub fn find_all<'a>(&'a self, key: &'a str) -> impl Iterator<Item = &'a S> + 'a {
        self.items().iter().filter(move |c| c.head() == Some(key))
    }
}

/// Deepest list nesting `parse` accepts. KiCad files nest a few tens of levels; the limit keeps a hostile file from
/// overflowing the stack in the recursive walks (and drops) of the tree.
pub const MAX_DEPTH: usize = 512;

/// Parse into a list of top-level expressions.
pub fn parse(text: &str) -> anyhow::Result<Vec<S>> {
    let b = text.as_bytes();
    let mut stack: Vec<Vec<S>> = vec![vec![]];
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_whitespace() {
            i += 1;
        } else if c == b'(' {
            anyhow::ensure!(stack.len() <= MAX_DEPTH, "sexpr: nested deeper than {MAX_DEPTH} lists at byte {i}");
            stack.push(vec![]);
            i += 1;
        } else if c == b')' {
            let done = stack.pop().ok_or_else(|| anyhow::anyhow!("sexpr: unbalanced ')'"))?;
            stack.last_mut().ok_or_else(|| anyhow::anyhow!("sexpr: unbalanced ')'"))?.push(S::List(done));
            i += 1;
        } else if c == b'"' {
            let mut s = String::new();
            let mut chars = text[i + 1..].char_indices();
            let mut end = None;
            while let Some((j, ch)) = chars.next() {
                match ch {
                    '"' => {
                        end = Some(j);
                        break;
                    }
                    '\\' => match chars.next() {
                        Some((_, 'n')) => s.push('\n'),
                        Some((_, 't')) => s.push('\t'),
                        Some((_, 'r')) => s.push('\r'),
                        Some((_, x)) => s.push(x),
                        None => s.push('\\'),
                    },
                    ch => s.push(ch),
                }
            }
            // an unterminated string runs to the end of the text
            i = end.map_or(b.len(), |j| i + 1 + j + 1);
            if let Some(top) = stack.last_mut() {
                top.push(S::Str(s));
            }
        } else {
            let st = i;
            while i < b.len() && !b[i].is_ascii_whitespace() && b[i] != b'(' && b[i] != b')' && b[i] != b'"' {
                i += 1;
            }
            if let Some(top) = stack.last_mut() {
                top.push(S::Atom(text[st..i].to_string()));
            }
        }
    }
    if stack.len() != 1 {
        anyhow::bail!("sexpr: unbalanced '('");
    }
    Ok(stack.pop().unwrap_or_default())
}

/// Strip `#` comments (outside strings), as in .kicad_dru.
pub fn strip_comments(text: &str) -> String {
    let mut out = String::new();
    for line in text.lines() {
        let mut q = false;
        let mut cut = line.len();
        for (i, ch) in line.char_indices() {
            if ch == '"' {
                q = !q;
            } else if ch == '#' && !q {
                cut = i;
                break;
            }
        }
        out.push_str(&line[..cut]);
        out.push('\n');
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parses() {
        let t = parse("(a (b \"x y\") (c 1 2))").unwrap();
        assert_eq!(t[0].head(), Some("a"));
        assert_eq!(t[0].find("b").unwrap().items()[1].text(), Some("x y"));
        assert_eq!(t[0].find("c").unwrap().items().len(), 3);
    }

    #[test]
    fn escapes_keep_multibyte_chars() {
        // A backslash before a multi-byte character used to split it (and panic on the next byte).
        let t = parse("(a \"\\é\\\"x\\n\\r\" \"ü\")").unwrap();
        assert_eq!(t[0].items()[1], S::Str("é\"x\n\r".into()));
        assert_eq!(t[0].items()[2], S::Str("ü".into()));
        assert_eq!(parse("\"\\").unwrap(), vec![S::Str("\\".into())]);
    }

    #[test]
    fn deep_nesting_is_an_error() {
        let ok = format!("{}{}", "(".repeat(MAX_DEPTH), ")".repeat(MAX_DEPTH));
        assert!(parse(&ok).is_ok());
        let deep = format!("{}{}", "(".repeat(MAX_DEPTH + 1), ")".repeat(MAX_DEPTH + 1));
        assert!(parse(&deep).is_err());
        assert!(parse(&"(".repeat(1_000_000)).is_err());
    }
}
