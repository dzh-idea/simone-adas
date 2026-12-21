"""Launch only a locally built Windows SimOne client with a bounded process lifetime."""
import argparse
import os
from pathlib import Path
import subprocess
import sys


def supervised(command, env, timeout):
    # A legacy InitSimOneAPI or Wait can block inside a vendor DLL. A thread
    # timeout cannot safely release it. Only terminate the client we created.
    with subprocess.Popen(command, env=env) as client:
        try:
            return client.wait(timeout=timeout)
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
            if client.poll() is None:
                client.terminate()
                try:
                    client.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    client.kill()
            code = 124 if isinstance(exc, subprocess.TimeoutExpired) else 130
            print(f"SimOne client interrupted ({code}). Evaluation save and bridge cleanup "
                  "are unconfirmed. End the simulator case before restarting.", file=sys.stderr)
            return code


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--client", type=Path, required=True, help="Path to simone_adas.exe")
    parser.add_argument("--runtime-dir", type=Path, help="Matching authorized x64 runtime folder")
    parser.add_argument("--timeout", type=int, default=420, help="Wall-clock limit in seconds")
    parser.add_argument("--check", action="store_true", help="Header check only, no DLL loading")
    parser.add_argument("options", nargs=argparse.REMAINDER, help="Use -- before client options")
    args = parser.parse_args()
    if args.timeout < 1 or (args.options and args.options[0] != "--"):
        parser.error("Use a positive timeout and separate client options with --")
    if args.check and args.options:
        parser.error("--check does not accept client options")
    client = args.client.resolve()
    if client.name.lower() != "simone_adas.exe" or not client.is_file():
        print("Build simone_adas with ADAS_WITH_SIMONE=ON and a licensed SIMONE_SDK_ROOT first.",
              file=sys.stderr)
        return 3
    env = os.environ.copy()
    if args.runtime_dir:
        env["SIMONE_RUNTIME_DIR"] = str(args.runtime_dir.resolve())
    options = ["--check"] if args.check else args.options[1:]
    try:
        return supervised([str(client), *options], env, args.timeout)
    except OSError as exc:
        print(f"Cannot start SimOne client: {exc}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
