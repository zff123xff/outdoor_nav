"""Own one isolated Linux launch process group until every live member exits."""
import os
from pathlib import Path
import signal
import subprocess
import time


class OwnedLaunch:
    def __init__(self, cmd, cwd):
        self._proc = subprocess.Popen(cmd, cwd=cwd, stdin=subprocess.DEVNULL,
                                      start_new_session=True)
        self.pid = self._proc.pid  # Also the new session and process-group ID.

    def leader_exited(self):
        # Do not poll()/wait() yet: keeping the leader unreaped reserves its
        # PID/PGID even if the launch process dies before its children.
        return os.waitid(os.P_PID, self.pid,
                         os.WEXITED | os.WNOHANG | os.WNOWAIT) is not None

    def group_alive(self):
        if not self.leader_exited():
            return True
        # killpg(..., 0) also sees zombies (including our reserved leader).
        # Check for live members only, scoped to this exact group/session.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdecimal():
                continue
            try:
                stat = (entry / 'stat').read_text(errors='replace')
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
            fields = stat[stat.rfind(')') + 2:].split()
            if (len(fields) >= 4 and fields[0] not in ('Z', 'X', 'x')
                    and int(fields[2]) == self.pid and int(fields[3]) == self.pid):
                return True
        return False

    def send(self, sig):
        try:
            os.killpg(self.pid, sig)
        except ProcessLookupError:
            pass

    def reap(self):
        if self.group_alive():
            raise RuntimeError('Cannot release an owned launch with live processes')
        return self._proc.wait()

    def shutdown(self):
        """Bounded shutdown for operator exit; never signal unrelated processes."""
        for sig, timeout in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            if not self.group_alive():
                self.reap()
                return True
            self.send(sig)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if not self.group_alive():
                    self.reap()
                    return True
                time.sleep(0.05)
        if not self.group_alive():
            self.reap()
            return True
        return False
