"""Runs loopback.py against tnc_pair: run_pair.py TNC_PAIR [--with-peer] [loopback.py's options]."""

import subprocess
import sys
from pathlib import Path


def main():
    program, *options = sys.argv[1:]
    with subprocess.Popen([program], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as pair:
        alpha, bravo = pair.stdout.readline().decode().split()
        if "--with-peer" in options:
            options.remove("--with-peer")
            options += ["--peer", bravo]
        driver = Path(__file__).with_name("loopback.py")
        done = subprocess.run([sys.executable, "-I", "-B", driver, alpha, *options], check=False)
        pair.stdin.close()  # which ends it
    return done.returncode or pair.returncode


if __name__ == "__main__":
    sys.exit(main())
