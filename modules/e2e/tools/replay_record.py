#!/usr/bin/env python3
"""Replay one record at 1x and clean up its own player after completion.

Some Cyber recorder versions print 'play finished.' but never exit. Success
requires that completion marker, not merely an expired timeout or exit 0.
Does not start planning/control; use only on an isolated replay bus.
"""
import argparse
import os
from pathlib import Path
import pty
import signal
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    parser.add_argument("log", type=Path)
    parser.add_argument("--timeout", type=float, default=150.0)
    args = parser.parse_args()
    if not args.record.is_file():
        parser.error("record is not a file")
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    # Do not silently overwrite the evidence from an earlier replay.
    with args.log.open("xb") as log:
        # Recorder polls terminal keys. /dev/null makes its termios loop spin
        # and flood stderr; a private PTY supplies a valid, idle input terminal.
        master, slave = pty.openpty()
        try:
            proc = subprocess.Popen(
                ["cyber_recorder", "play", "-r", "1.0", "-f", str(args.record.resolve())],
                stdin=slave, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)
        except BaseException:
            os.close(master)
            raise
        finally:
            os.close(slave)
        completed = False
        start = time.monotonic()
        try:
            with args.log.open("rb") as reader:
                recent = b""
                while time.monotonic() - start < args.timeout:
                    if args.log.stat().st_size > 16 * 1024 * 1024:
                        break  # bounded diagnostic output, not an endless flood
                    recent = (recent + reader.read(65536))[-1024:]
                    if b"play finished." in recent:
                        completed = True
                        # Allow the last image's inference/publication to finish.
                        time.sleep(1.0)
                        break
                    if proc.poll() is not None:
                        break
                    time.sleep(0.2)
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if proc.poll() is not None:
                    break
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=3)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
            proc.wait()
            os.close(master)
        if not completed:
            parser.exit(1, f"Replay incomplete (exit {proc.returncode}); inspect {args.log}\n")
        print(f"Replay complete; player exit={proc.returncode}; log={args.log}")


if __name__ == "__main__":
    main()
