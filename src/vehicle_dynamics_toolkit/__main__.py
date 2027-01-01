"""Use the VDT CLI, preserving the legacy flag-only showcase invocation."""

import sys

from .cli import main

if __name__ == "__main__":
    args = sys.argv[1:]
    if not args or (args[0].startswith("-") and args[0] not in ("-h", "--help")):
        args.insert(0, "showcase")
    raise SystemExit(main(args))
