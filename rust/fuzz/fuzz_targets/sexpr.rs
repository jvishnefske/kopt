//! Fuzz kopt's S-expression reader (`kopt::sexpr::parse`, `strip_comments`)
//! and the `.kicad_dru` rules parser on top of it (`kopt::rules::parse_dru`).
//! Boards, netlists and rule files are user files.
//!
//! Oracles: no panic; a parsed tree, written back with atoms bare and
//! strings quoted (`\"`, `\\`, `\n`, `\t`, `\r` escaped), parses to the same tree.
#![no_main]
#![forbid(unsafe_code)]

use kopt::rules::parse_dru;
use kopt::sexpr::{parse, strip_comments, S};
use libfuzzer_sys::fuzz_target;

fn write(s: &S, out: &mut String) {
    match s {
        S::Atom(a) => out.push_str(a),
        S::Str(t) => {
            out.push('"');
            for c in t.chars() {
                match c {
                    '"' => out.push_str("\\\""),
                    '\\' => out.push_str("\\\\"),
                    '\n' => out.push_str("\\n"),
                    '\t' => out.push_str("\\t"),
                    '\r' => out.push_str("\\r"),
                    c => out.push(c),
                }
            }
            out.push('"');
        }
        S::List(items) => {
            out.push('(');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push(' ');
                }
                write(item, out);
            }
            out.push(')');
        }
    }
}

fuzz_target!(|data: &[u8]| {
    let Ok(text) = core::str::from_utf8(data) else {
        return;
    };
    if let Ok(tree) = parse(text) {
        let mut written = String::new();
        for (i, top) in tree.iter().enumerate() {
            if i > 0 {
                written.push(' ');
            }
            write(top, &mut written);
        }
        let again = parse(&written).unwrap_or_else(|e| panic!("{written:?} does not parse: {e}"));
        assert_eq!(again, tree, "written as {written:?}");
    }
    let _ = strip_comments(text);
    let _ = parse_dru(text);
});
