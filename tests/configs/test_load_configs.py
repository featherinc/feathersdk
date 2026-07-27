import pytest
from feathersdk.configs import load_configs, PyDBaseModel
from feathersdk.utils import Path, format_exc


class FeatherTestConfig(PyDBaseModel):
    val_c: float
    val_a: int
    val_b: str


_CURR_DIR = Path(__file__).parent


def test_load_configs():
    config = load_configs(_CURR_DIR / "example_conf" / "featherconf.py")
    assert FeatherTestConfig.model_validate_json(config.model_dump_json()) == FeatherTestConfig(val_c=1.0, val_a=1, val_b="val_b")


def test_error_in_loading():
    """Make sure errors show a useful stack trace."""
    try:
        load_configs(_CURR_DIR / "error_conf" / "featherconf_error.py")
    except Exception as e:
        tb = format_exc()
        strings = [
            "ZeroDivisionError: division by zero",
            "return 1 / 0",
            f"{_CURR_DIR / 'error_conf' / 'subfolder' / 'error_module.py'}",
            f"{_CURR_DIR / 'error_conf' / 'featherconf_error.py'}",
        ]

        for string in strings:
            assert string in tb
