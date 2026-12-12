"""Deprecated stdin shell, still started by ``cap_load_guard.ps1``.

Same stdin/stdout contract as the original script:

    stdin   set <W> | on | off | status | verify | calibrate | quit
    stdout  commands: ...
            load ON | load OFF
            setpoint <W>W, load OFF
            state=ON setpoint=60.0W V=23.6 I=2.540 P=60.00W

Everything else lives in the :mod:`atorch_dl24` package.
"""

import sys

from atorch_dl24.cli import main

if __name__ == "__main__":
    sys.exit(main(["shell", *sys.argv[1:]]))
