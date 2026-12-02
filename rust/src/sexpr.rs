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
            stack.push(vec![]);
            i += 1;
        } else if c == b')' {
            let done = stack.pop().ok_or_else(|| anyhow::anyhow!("sexpr: unbalanced ')'"))?;
            stack.last_mut().ok_or_else(|| anyhow::anyhow!("sexpr: unbalanced ')'"))?.push(S::List(done));
            i += 1;
        } else if c == b'"' {
            let mut s = String::new();
            i += 1;
            while i < b.len() && b[i] != b'"' {
                if b[i] == b'\\' && i + 1 < b.len() {
                    i += 1;
                    s.push(match b[i] {
                        b'n' => '\n',
                        b't' => '\t',
                        x => x as char,
                    });
                } else {
                    // multi-byte utf-8: copy the char
                    let ch = text[i..].chars().next().unwrap();
                    s.push(ch);
                    i += ch.len_utf8() - 1;
                }
                i += 1;
            }
            i += 1;
            stack.last_mut().unwrap().push(S::Str(s));
        } else {
            let st = i;
            while i < b.len() && !b[i].is_ascii_whitespace() && b[i] != b'(' && b[i] != b')' && b[i] != b'"' {
                i += 1;
            }
            stack.last_mut().unwrap().push(S::Atom(text[st..i].to_string()));
        }
    }
    if stack.len() != 1 {
        anyhow::bail!("sexpr: unbalanced '('");
    }
    Ok(stack.pop().unwrap())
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
}
