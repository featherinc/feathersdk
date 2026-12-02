"""Feather SDK command-line interface (``feathercli``)."""

from feathersdk.utils.feathertypes import Any


_PRINT_ENABLED = True
def set_print_enabled(enabled: bool) -> None:
    """Set whether printing to the console is enabled."""
    global _PRINT_ENABLED
    _PRINT_ENABLED = enabled


def print_cli(*args: Any, **kwargs: Any) -> None:
    """Print a message to the console if printing is enabled."""
    if _PRINT_ENABLED:
        print("[feathercli] ", *args, **kwargs)
