"""Fuzz kopt's pure-Python S-expression reader (kopt/sexpr.py) and the .kicad_dru rules parser on it.

Oracles: sexpr.parse raises only ValueError (its documented error); a parsed tree written back with every atom and
string quoted (\\" \\\\ \\n \\r \\t escaped) parses to the same tree (atoms and strings are both str);
strip_comments and rules.parse_dru never raise.

    python fuzz/fuzz_sexpr.py fuzz/corpus/sexpr -dict=fuzz/sexpr.dict -max_total_time=60
"""
import os
import sys

import atheris

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

with atheris.instrument_imports():
    from kopt import rules, sexpr

_QUOTE = {'"': '\\"', '\\': '\\\\', '\n': '\\n', '\r': '\\r', '\t': '\\t'}


def write(node):
    if isinstance(node, list):
        return '(' + ' '.join(write(x) for x in node) + ')'
    return '"' + ''.join(_QUOTE.get(c, c) for c in node) + '"'


def test_one(data):
    fdp = atheris.FuzzedDataProvider(data)
    text = fdp.ConsumeUnicodeNoSurrogates(len(data))
    try:
        tree = sexpr.parse(text)
    except ValueError:
        tree = None
    # Deep trees would hit Python's recursion limit in the writer, not in the reader under test.
    if tree is not None and text.count('(') < 200:
        again = sexpr.parse(' '.join(write(x) for x in tree))
        assert again == tree, (text, again, tree)
    sexpr.strip_comments(text)
    rules.parse_dru(text)


def main():
    atheris.Setup(sys.argv, test_one)
    atheris.Fuzz()


if __name__ == '__main__':
    main()
