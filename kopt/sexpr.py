"""Minimal s-expression reader for KiCad files (stackup, .kicad_dru rules). Pure python."""
import re

_TOK = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))', re.S)
_ESC = re.compile(r'\\(.)', re.S)
# KiCad writes \n, \r, \t, \" and \\ in quoted strings; any other escaped character stands for itself.
_ESCAPES = {'n': '\n', 'r': '\r', 't': '\t'}


def _unescape(s):
    return _ESC.sub(lambda m: _ESCAPES.get(m.group(1), m.group(1)), s) if '\\' in s else s


def parse(text):
    """Parse text into nested lists; strings stay str, atoms stay str. Comments (# to EOL) are stripped for dru.
    Raises ValueError on a bad token or unbalanced parentheses."""
    stack, cur = [], []
    pos = 0
    n = len(text)
    while pos < n:
        m = _TOK.match(text, pos)
        if not m:
            if text[pos:].strip() == '':
                break
            raise ValueError(f'sexpr: bad token at {pos}: {text[pos:pos + 30]!r}')
        pos = m.end()
        if m.group(1):
            stack.append(cur); cur = []
        elif m.group(2):
            if not stack:
                raise ValueError(f"sexpr: unbalanced ')' at {m.start(2)}")
            done = cur; cur = stack.pop(); cur.append(done)
        elif m.group(3) is not None:
            cur.append(_unescape(m.group(3)))
        else:
            cur.append(m.group(4))
    if stack:
        raise ValueError("sexpr: unbalanced '('")
    return cur


def strip_comments(text):
    out = []
    for line in text.splitlines():
        q = False
        for i, ch in enumerate(line):
            if ch == '"':
                q = not q
            elif ch == '#' and not q:
                line = line[:i]; break
        out.append(line)
    return '\n'.join(out)


def find(node, key):
    """First child list whose head == key."""
    for c in node:
        if isinstance(c, list) and c and c[0] == key:
            return c
    return None


def find_all(node, key):
    return [c for c in node if isinstance(c, list) and c and c[0] == key]


def extract_block(text, head):
    """Return the balanced '(head ...)' substring (first occurrence) without parsing the whole file."""
    i = text.find('(' + head)
    if i < 0:
        return None
    depth = 0; q = False; j = i
    while j < len(text):
        ch = text[j]
        if ch == '"' and text[j - 1] != '\\':
            q = not q
        elif not q:
            if ch == '(':
                depth += 1
            elif ch == ')':
                depth -= 1
                if depth == 0:
                    return text[i:j + 1]
        j += 1
    return None
