from feathersdk.configs import export_config, PyDBaseModel
from .subfolder.error_module import run_something_that_errors


class FeatherTestConfigError(PyDBaseModel):
    val: int


export_config(FeatherTestConfigError(val=run_something_that_errors()))
