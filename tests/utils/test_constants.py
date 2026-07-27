from feathersdk.utils.constants import set_root_feather_path, _set_in_configs, get_root_feather_path
from feathersdk.utils.feathertypes import Path
import pytest


def test_cant_modify_constants_during_runtime():
    """Make sure we can't modify constants during runtime."""
    with pytest.raises(RuntimeError, match="Can only modify constants when constructing configs, not during runtime."):
        set_root_feather_path(Path("/tmp/test"))
    
    old_path = get_root_feather_path()
    _set_in_configs(True)
    set_root_feather_path(Path("/tmp/test"))
    _set_in_configs(False)
    
    with pytest.raises(RuntimeError, match="Can only modify constants when constructing configs, not during runtime."):
        set_root_feather_path(Path("/tmp/test"))

    _set_in_configs(True)
    set_root_feather_path(old_path)
    _set_in_configs(False)
