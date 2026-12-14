"""Launch plumbing every GUI app here needs. Vendor this file, do not rewrite it.

Three things that get reinvented every time, and the reason each one bites:

`safe_streams()`    pythonw.exe gives a process no stdout and no stderr - they are
                    literally None. The first print() or traceback raises
                    AttributeError and the window dies with no message and no log.
                    Call this first, before anything else can print.

`windowless()`      Something else may have launched you under python.exe with a
                    console attached - hex-launcher does exactly this. Re-exec
                    under pythonw.exe and let the console go.

`is_cli()`          Tells the two apart, so a GUI app started with arguments still
                    behaves like a command-line tool and prints where you can read
                    it.

Typical main:

    from applaunch import safe_streams, windowless, is_cli

    def main(argv=None):
        safe_streams()
        args = parse_args(argv)
        if not is_cli(args):
            windowless()          # no-op once we are already under pythonw
            return run_gui()
        return run_cli(args)
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

_GUARD = "APPKIT_RELAUNCHED"


def safe_streams() -> None:
    """Give the process working stdout and stderr, and UTF-8 on Windows.

    Under pythonw both streams are None. Anything that prints - a stray print,
    a traceback, a library warning - would otherwise take the app down."""
    for name in ("stdout", "stderr"):
        stream = getattr(sys, name, None)
        if stream is None:
            setattr(sys, name, open(os.devnull, "w", encoding="utf-8"))
            continue
        if sys.platform == "win32":
            try:
                stream.reconfigure(encoding="utf-8")
            except Exception:
                pass


def under_pythonw() -> bool:
    return Path(sys.executable).name.lower() == "pythonw.exe"


def windowless() -> None:
    """Re-exec under pythonw.exe so no console is left behind, then exit.

    A no-op when already under pythonw, when pythonw is missing, or when the
    guard variable says we have been here once. That guard is what stops a
    relaunch loop if the detection is ever wrong."""
    if sys.platform != "win32" or under_pythonw():
        return
    if os.environ.get(_GUARD):
        return
    pyw = Path(sys.executable).with_name("pythonw.exe")
    if not pyw.is_file():
        return

    env = dict(os.environ, **{_GUARD: "1"})
    flags = 0
    for name in ("CREATE_NO_WINDOW", "DETACHED_PROCESS"):
        flags |= getattr(subprocess, name, 0)
    argv = list(sys.argv)
    cwd = os.getcwd()
    main = Path(argv[0]) if argv else Path()
    if main.name == "__main__.py":
        # Started as `python -m pkg`, or through a launcher shim's runpy: argv[0]
        # is pkg/__main__.py, which fails as a plain script (relative imports).
        # Relaunch as a module from the package's parent folder instead.
        argv = ["-m", main.parent.name, *argv[1:]]
        cwd = str(main.parent.parent)
    try:
        subprocess.Popen(
            [str(pyw), "-B", *argv],
            cwd=cwd,
            env=env,
            creationflags=flags,
            close_fds=True,
        )
    except Exception:
        return          # better a console than no app
    sys.exit(0)


def is_cli(args=None, argv: list[str] | None = None) -> bool:
    """True when the user clearly meant the terminal.

    Pass a parsed argparse namespace and it looks for a `cli` flag; otherwise it
    falls back to 'were there any arguments at all'."""
    if args is not None and getattr(args, "cli", False):
        return True
    if argv is None:
        argv = sys.argv[1:]
    return bool(argv)
