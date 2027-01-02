"""Checks for the file names and programs the Python tools take from their command line.

The scripts hand these values to open(), shutil and subprocess, and many of them are run by an agent rather than
typed by a person. A slip in such a command line must not be able to read or overwrite an arbitrary file, nor start
an arbitrary program. Every such value goes through this module first, and only the checked result is used after that:

- checked_path: resolves the name (symlinks followed) and refuses it unless it lies in an allowed root: this
  checkout or one beside it, the working directory, the temporary directory, the read-only Nix store, or a
  directory listed in $KOPT_PATH_ROOTS (separated by os.pathsep);
- checked_program: finds a program (a path, or a name on PATH) and refuses one that is neither in an allowed root
  nor in a PATH directory;
- checked_seconds: turns a time limit into plain digits for a child process, to the millisecond.

A refusal is a SystemExit that names the value, raised before anything is read, written or run.
"""
import os
import shutil
import tempfile

CHECKOUT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
ROOTS_ENV = 'KOPT_PATH_ROOTS'


def allowed_roots():
    """The resolved directories a command-line path may live in; never the filesystem root itself."""
    tmp = tempfile.gettempdir()
    roots = [CHECKOUT, os.path.dirname(CHECKOUT), os.getcwd(), tmp, '/nix/store']
    if os.path.basename(tmp).startswith('nix-shell.'):   # `nix develop` puts TMPDIR in a directory of its own
        roots.append(os.path.dirname(tmp))
    roots += os.environ.get(ROOTS_ENV, '').split(os.pathsep)
    return [r for r in (os.path.realpath(x) for x in roots if x) if r != os.path.sep]


def _under(path, roots):
    """`path` unchanged when it is one of `roots` or lies below one."""
    roots = tuple(roots)
    refusal = f'{path}: outside the allowed directories; add its directory to ${ROOTS_ENV} to allow it'
    if not path.startswith(roots):
        raise SystemExit(refusal)
    # the prefix test alone would accept /src/kopt-old for the root /src/kopt
    if not any(path == r or path.startswith(r + os.path.sep) for r in roots):
        raise SystemExit(refusal)
    return path


def checked_path(value):
    """The resolved absolute form of the path `value`, which must lie in an allowed root."""
    return _under(os.path.realpath(os.fspath(value)), allowed_roots())


def checked_program(value):
    """The absolute path of the program `value` (a path, or a name looked up on PATH)."""
    name = os.fspath(value)
    found = None if name.startswith('-') else shutil.which(name)
    if found is None:
        raise SystemExit(f'{name}: no such program')
    path_dirs = [os.path.abspath(d) for d in os.environ.get('PATH', '').split(os.pathsep) if d]
    return _under(os.path.abspath(found), allowed_roots() + path_dirs)


def checked_seconds(value):
    """The time limit `value`, a positive number of seconds, as the text to pass on to a child process."""
    try:
        milliseconds = int(float(value) * 1000)
    except (OverflowError, ValueError):   # inf, nan or no number at all
        milliseconds = 0
    if milliseconds <= 0:
        raise SystemExit(f'{value!r}: expected a positive number of seconds')
    return str(milliseconds / 1000)
