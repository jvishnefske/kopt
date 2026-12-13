"""kopt/sexpr.py and the .kicad_dru reader on it: malformed input (found by fuzz/fuzz_sexpr.py)."""
import pytest

from kopt import sexpr
from kopt.rules import parse_dru


def test_parses_lists_atoms_and_strings():
    assert sexpr.parse('(a (b "x y") (c 1 2))') == [['a', ['b', 'x y'], ['c', '1', '2']]]


def test_escapes_keep_non_ascii_text():
    # unicode_escape on the UTF-8 bytes turned non-ASCII text in an escaped string into mojibake
    assert sexpr.parse('(a "é \\"q\\" \\n\\t\\r ü\\\\")') == [['a', 'é "q" \n\t\r ü\\']]
    assert sexpr.parse('"\\é \\x41"') == ['é x41']


@pytest.mark.parametrize('text', [')', '(a))', '(a', '((a)', '(a "b)'])
def test_unbalanced_is_a_value_error(text):
    # an unbalanced ')' raised IndexError; an unbalanced '(' returned the innermost partial list
    with pytest.raises(ValueError):
        sexpr.parse(text)


@pytest.mark.parametrize('text', ['(rule)', '(rule a (constraint))', '(rule a (constraint clearance (min)))',
                                  '(rule a (condition) (layer))', '(rule a (constraint clearance (min -)))',
                                  '(rule a (constraint clearance (min e)))', '(rule a', ')'])
def test_malformed_rules_do_not_raise(text):
    parse_dru(text)


def test_short_rules_read_as_empty():
    assert parse_dru('(rule)') == [{'name': '', 'condition': '', 'constraints': [], 'layer': None}]
    assert parse_dru('(rule a (constraint clearance (min)))')[0]['constraints'] == [
        {'kind': 'clearance', 'args': [], 'min': None}]
    assert parse_dru('(rule a') == []
