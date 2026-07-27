from feathersdk.configs import export_config, PyDBaseModel
from .main_conf.val_c import _VAL_C
from .outer.outer_inner.outer_inner_two.val_a import get_val_a
from .outer.val_b import get_val_b


class FeatherTestConfig(PyDBaseModel):
    val_c: float
    val_a: int
    val_b: str


export_config(FeatherTestConfig(val_c=_VAL_C, val_a=get_val_a(), val_b=get_val_b()))
