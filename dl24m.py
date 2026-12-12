"""Deprecated entry point, kept so old shortcuts keep working.

The library now lives in the :mod:`atorch_dl24` package::

    python -m atorch_dl24 status
    python -m atorch_dl24 set 60 --run
    python -m atorch_dl24 serve

``python dl24m.py 60`` still programmes a 60 W setpoint (and verifies it with
a short blip), which is what the old sweep/identify/place script did - but
without the 732 press sweep.
"""

import sys

from atorch_dl24.cli import main

if __name__ == "__main__":
    print(
        "dl24m.py is deprecated - use 'python -m atorch_dl24 set <watts>'",
        file=sys.stderr,
    )
    sys.exit(main(["set", *sys.argv[1:]]))
