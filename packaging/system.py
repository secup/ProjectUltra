"""What every package script shares: a command that must succeed."""

import subprocess
import sys


class Fault(Exception):
    """Why there is no package, in plain words."""


def run(*command, show=False, env=None, cwd=None):
    """What the command printed; `show` lets it print as it goes instead."""
    command = [str(word) for word in command]
    sys.stdout.flush()
    done = subprocess.run(command, env=env, cwd=cwd, text=True, check=False,
                          stdout=None if show else subprocess.PIPE,
                          stderr=None if show else subprocess.STDOUT)
    if done.returncode != 0:
        raise Fault(f"failed: {' '.join(command)}\n{done.stdout or ''}")
    return done.stdout or ""
