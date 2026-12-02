"""``python -m feathersdk`` runs the same CLI as ``feathercli``."""

import sys

from feathersdk.cli.cli import main

if __name__ == "__main__":
    sys.exit(main())
