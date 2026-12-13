"""Isaac tests: Kit cannot shut down cleanly inside pytest (its fast shutdown exits with 0 and
would hide failures), so once an Isaac backend was started the process exits here, after the
summary, with pytest's own status."""

import os
import sys


def pytest_sessionfinish(session, exitstatus):
    session.config._openyam_exitstatus = int(exitstatus)


def pytest_unconfigure(config):
    if os.environ.get("OPENYAM_ISAAC_STARTED") == "1":
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(getattr(config, "_openyam_exitstatus", 1))
