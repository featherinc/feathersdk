"""Copy the Feather SDK example notebook into a working directory."""

from pathlib import Path
from shutil import copy2

from feathersdk.cli import print_cli
from feathersdk.utils.feathertypes import Optional, Union


EXAMPLE_NAME = "feathersdk_example.ipynb"
EXAMPLE_SRC = Path(__file__).resolve().parent / EXAMPLE_NAME


def copy_example(output: Optional[Union[str, Path]] = None) -> Path:
    """Copy ``feathersdk_example.ipynb`` to the requested location.

    Args:
        output: Destination path. If omitted, copies into the current working directory as ``feathersdk_example.ipynb``.
        If ``output`` is an existing directory, copies into it with the same filename. Otherwise, copies to exactly
        the given path.

    Returns:
        The path the notebook was copied to.
    """
    if not EXAMPLE_SRC.is_file():
        raise FileNotFoundError(f"Example notebook not found at {EXAMPLE_SRC}")

    if output is None:
        dest = Path.cwd() / EXAMPLE_NAME
    else:
        dest = Path(output).expanduser()
        if dest.is_dir():
            dest = dest / EXAMPLE_NAME

    dest.parent.mkdir(parents=True, exist_ok=True)
    copy2(EXAMPLE_SRC, dest)
    print_cli(f"Copied example notebook to {dest}")
    return dest
