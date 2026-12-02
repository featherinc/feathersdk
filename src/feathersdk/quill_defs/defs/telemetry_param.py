from quill import (
    QuillDefinition, QuillStruct, QuillConstant, QuillEnum, CONST_STRING, BOOL, UINT16, UINT8, QuillArray, QuillCode, Language,
)
from .data_type import _DATA_TYPE, DataType
from typing import Optional, Any, Iterable, List, Set, Dict, Tuple

# Various useful constants for actuator parameters.
SMALL_TELEMETRY_SIZE = 10
LARGE_TELEMETRY_SIZE = 150
NAN = float("nan")
INF = float("inf")
NINF = float("-inf")

TIMESTAMP_SUFFIX = QuillConstant("TIMESTAMP_SUFFIX", CONST_STRING, "_TS", use_macro=True)
"""The suffix for timestamp parameters."""

TS_DTYPE = DataType.F64
"""The data type of timestamp parameters."""


class TelemetryParam(QuillStruct):
    """Base class for all telemetry parameters.
    
    Pass the `_generic_type` keyword argument when constructing new instances. `pcode` and `timestamp_pcode` are
    integer placeholders until `finalize_params()` replaces them with the generated pcode enum.

    After building all parameters, call `finalize_params()`. See that function for more details.
    """
    _GENERIC = True

    param_name = CONST_STRING
    """The name of the parameter."""
    max_telemetry_size = UINT16
    """The maximum telemetry size of the parameter."""
    readable = BOOL
    """Whether the parameter is readable."""
    writable = BOOL
    """Whether the parameter is writable."""
    is_timestamp_param = BOOL
    """Whether the parameter is a timestamp parameter."""
    dtype = _DATA_TYPE
    """The data type of the parameter."""

    # Placeholder integer fields. `finalize_params` replaces both with the generated pcode enum.
    pcode: QuillDefinition = UINT8
    """The pcode of the parameter."""
    timestamp_pcode: QuillDefinition = UINT8
    """The pcode of the timestamp parameter."""

    def __call__(
        self,
        *args: Any,
        name: Optional[str] = None,
        docstring: Optional[str] = None,
        _shared_ts_name: Optional[str] = None,
        _is_ts_param: bool = False,
        **kwargs: Any
    ) -> QuillConstant:
        """Creates a new parameter constant with the given name and kwargs.
        
        A few rules to follow:
            - You must pass in at least all the fields that are required by the TelemetryParam base class, and by the
              subclass you are calling this on. EG: `param_name`, `dtype`, `max_telemetry_size`, etc.
            - Do not pass in the fields `pcode`, `timestamp_pcode`, or `is_timestamp_param` explicitly. They are 
              set automatically.
            - If this parameter will share a timestamp with another parameter, pass in the name you want to use for the
              shared timestamp parameter via the `_shared_ts_name` keyword argument (not including the `_TS` suffix). 
              Any parameters which have the same `_shared_ts_name` will share a timestamp. Otherwise it is assumed that
              this parameter requires its own independent timestamp parameter.
            - If you want to specify the docstring for the parameter, pass in the `docstring` keyword argument.
              Docstrings will not be auto-generated from constructor code.
            - Do not set `_is_ts_param` explicitly. It is set automatically.
        
        After building all parameters, call `finalize_params()`. See that function for more details.
        """
        # Validate the inputs.
        for key in ["pcode", "timestamp_pcode", "is_timestamp_param"]:
            assert key not in kwargs, f"cannot pass in `{key}` explicitly, will be set when calling `finalize_params()`"

        # Build the parameter constant.
        kwargs["pcode"], kwargs["timestamp_pcode"], kwargs["is_timestamp_param"] = 0, 0, _is_ts_param
        ret = super().__call__(*args, name=name if name is not None else kwargs["param_name"], **kwargs)
        if docstring is not None:
            ret.__doc__ = docstring

        # Set if this parameter shares a timestamp with another parameter.
        ret._shared_ts_name = _shared_ts_name  # type: ignore
        
        return ret


def _get_param_docstring(param: QuillConstant) -> str:
    """Might change this to be smarter later, idk..."""
    return param.__doc__ if param.__doc__ is not None else "NO DOCSTRING PROVIDED"


def _get_param_ts_prefix(param: QuillConstant) -> str:
    """Name the timestamp is based on, without the ``_TS`` suffix."""
    shared_ts_name = param._shared_ts_name  # type: ignore
    return str(param.data["param_name"]) if shared_ts_name is None else shared_ts_name


def _get_param_ts_name(param: QuillConstant) -> str:
    return f"{_get_param_ts_prefix(param)}{TIMESTAMP_SUFFIX.data}"


def _timestamp_docstring(param: QuillConstant) -> str:
    return f"Timestamp of the `{_get_param_ts_prefix(param)}` parameter"


def _py_param_set_assign_line(
    param: QuillConstant, pcode_class: QuillEnum, all_params_name: str, generating_obj_name: str
) -> str:
    """One indented ``{generating_obj_name}Parameters`` assignment and its parameter docstring."""
    name = param.data["param_name"]
    generic_name = param.data["_generic_type"].__name__
    pcode = param.data["pcode"]
    doc = pcode_class.docstrings.get(name, "")
    member_doc = pcode_class._python_member_docstring(doc) if doc else ""
    return f"    {name}: {generating_obj_name}[{generic_name}] = {all_params_name}[{pcode}]{member_doc}"


def finalize_params(
    params: Iterable[QuillConstant], 
    timestamp_kwargs: Dict[str, Any],
    actuator_name: str,
    act_class_prefix: Optional[str] = None,
    pcode_class_name: Optional[str] = None, 
    all_params_name: Optional[str] = None,
    py_param_set_name: Optional[str] = None,
    py_param_const_name: Optional[str] = None,
) -> Tuple[List[QuillConstant], QuillEnum, QuillConstant, QuillCode]:
    """Call after creating all parameters for an actuator, and this will do any final setup.
    
    This will:
        - Add in all the timestamp parameters. It is assumed that all parameters in the given `params` iterable
          require their own independent timestamp parameter, unless you passed `_shared_ts_name` when constructing the 
          parameter.
        - Create the pcode enum with priority 10 and set the `pcode` and `timestamp_pcode` fields on each parameter.
          Priority 10 emits that enum before the other definitions in the same file, which default to priority 0.
          That includes the parameter struct, which is usually written earlier in the source and refers to the enum.
        - Sort the parameters by pcode so they can be easily indexed by pcode.
        - Create the array constant of all parameters.
        - Build the python parameter set class code.
    
    In general, you would use this function like so:

    ```python
    from .telemetry_param import TelemetryParam, finalize_params
    from .data_type import DataType

    class MyTelemetryParam(TelemetryParam):
        attr = INT32
    
    _MY_ACT_PARAM = MyTelemetryParam()

    # No timestamps declared here
    my_params = [
        _MY_ACT_PARAM(
            param_name="my_param", dtype=DataType.F32, max_telemetry_size=10, readable=True, writable=True, attr=10,
        ),
        ...
    ]

    my_params, MyParamCodes, my_all_params, MY_PY_PARAM_SET_CODE = finalize_params(
        params=my_params, timestamp_kwargs={'attr': 0}, act_class_prefix="My"
    )
    ```
    
    Args:
        params (Iterable[QuillConstant]): The parameters to finalize.
        timestamp_kwargs (Dict[str, Any]): A dictionary of keyword arguments to pass to the timestamp parameter 
            constructor when building timestamp parameters. It should not include any of the fields that are banned
            when calling `__call__` on the TelemetryParam base class. It also should not include the `param_name` field,
            as it is automatically set to the name of the parameter with the `_TS` suffix (or, the specified 
            `_shared_ts_name` if one was passed in when constructing the parameter), nor the `dtype` field, as it
            is automatically set to `TIMESTAMP_DTYPE`, nor `readable` or `writable` since it is neither.
        actuator_name (str): The name of the actuator type. This is used in docstrings.
        act_class_prefix (str): The prefix to use for the names of the classes for this actuator type. If given, then
            class names will default to a generic name using this as the prefix (unless overridden by the other kwargs).
        pcode_class_name (str): The name of the class to use for the pcode enum. If None, then `act_class_prefix` must
            be passed and we will use the name `{act_class_prefix}ParamCode`.
        all_params_name (str): The name of the array constant to create for all parameters. If None, then 
            `act_class_prefix` must be passed and we will use the name `{act_class_prefix.lower()}_all_params`.
        py_param_set_name (str): The name of the class to use for the python parameter set class code.
            If None, then `act_class_prefix` must be passed and we will use the name `_{act_class_prefix}Parameters`.
        py_param_const_name (str): The name to use for the instantiation of the python parameter set class
            that is used within python code for all the params. If None, then `act_class_prefix` must be passed and we 
            will use the name `{act_class_prefix.upper()}_PARAMS`.
    Returns:
        Tuple[List[QuillConstant], QuillEnum, QuillConstant, QuillCode]: A tuple containing:
            - The finalized parameters.
            - The pcode enum, emitted at priority 10.
            - The array constant of all parameters.
            - The python parameter set class code.
    """
    params = list(params)

    # A bunch of input validation.
    if len(params) == 0:
        raise ValueError("`params` iterable is empty")
    if not isinstance(timestamp_kwargs, dict):
        raise ValueError("`timestamp_kwargs` must be a dict")
    if not all(isinstance(k, str) for k in timestamp_kwargs):
        raise ValueError("`timestamp_kwargs` keys must all be strings")
    if not all(isinstance(c, QuillConstant) for c in params):
        raise ValueError("`params` values must all be QuillConstant instances")
    
    generating_obj, generating_class = params[0].data_type, params[0].data_type.__class__
    if not isinstance(generating_obj, TelemetryParam):
        raise ValueError(f"All parameters must be generated by a class that inherits from ``TelemetryParam``")
    if not issubclass(generating_class, TelemetryParam):
        raise ValueError(f"All parameters must be generated by a class that inherits from ``TelemetryParam``")
    if not all(isinstance(c.data_type, generating_class) for c in params):
        raise ValueError("All parameters must be of the same class")
    if not all(hasattr(c, "_shared_ts_name") for c in params):
        raise ValueError("All parameters must have been generated by a class that inherits from ``TelemetryParam``")
    
    for key in ["param_name", "dtype", "readable", "writable"]:
        if key in timestamp_kwargs:
            raise ValueError(f"`timestamp_kwargs` cannot include the `{key}` field")
    
    # Clean up the input kwargs class names.
    if pcode_class_name is None:
        assert act_class_prefix is not None, "`act_class_prefix` must be passed if `pcode_class_name` is not passed"
        pcode_class_name = f"{act_class_prefix}ParamCode" if act_class_prefix is not None else "ParamCode"
    if all_params_name is None:
        assert act_class_prefix is not None, "`act_class_prefix` must be passed if `all_params_name` is not passed"
        all_params_name = f"{act_class_prefix.lower()}_all_params" if act_class_prefix is not None else "all_params"
    if py_param_set_name is None:
        assert act_class_prefix is not None, "`act_class_prefix` must be passed if `py_param_set_name` is not passed"
        py_param_set_name = f"_{act_class_prefix}Parameters" if act_class_prefix is not None else "Parameters"
    if py_param_const_name is None:
        assert act_class_prefix is not None, "`act_class_prefix` must be passed if `py_param_const_name` is not passed"
        py_param_const_name = f"{act_class_prefix.upper()}_PARAMS" if act_class_prefix is not None else "PARAMS"
    
    # Create all needed timestamp parameters.
    created_ts_params: Set[str] = set()
    new_params: List[QuillConstant] = []

    for param in params:
        param_ts_name = _get_param_ts_name(param)
        if param_ts_name not in created_ts_params:
            created_ts_params.add(param_ts_name)
            new_params.append(generating_obj(
                param_name=param_ts_name,
                dtype=TS_DTYPE,
                max_telemetry_size=param.data["max_telemetry_size"],
                readable=False,
                writable=False,
                _generic_type=float,
                _is_ts_param=True,
                docstring=_timestamp_docstring(param),
                **timestamp_kwargs,
            ))
    
    params.extend(new_params)

    # Sort and create Pcodes for the parameters.
    params.sort(key=lambda x: x.data["param_name"])
    pcode_data_type = UINT8 if len(params) <= 255 else UINT16
    _pcode_class = QuillEnum(
        name=pcode_class_name, 
        data_type=pcode_data_type,
        values={param.data["param_name"]: i for i, param in enumerate(params)},
        docstrings={param.data["param_name"]: _get_param_docstring(param) for param in params},
        include_enum_size=True,
        unique_values=True,
        auto_insert_c_enum_name=True,
        priority=10,
    )
    _pcode_class.__doc__ = f"Parameter codes for `{generating_class.__name__}` parameters"

    # Bind the placeholder integer fields to this enum, then fill in each parameter.
    for struct in {param.data_type for param in params}:
        assert isinstance(struct, QuillStruct), "All parameters must be of a QuillStruct subclass"
        struct.fields["pcode"] = _pcode_class
        struct.fields["timestamp_pcode"] = _pcode_class
    generating_class.pcode = _pcode_class
    generating_class.timestamp_pcode = _pcode_class
    
    # Assign the pcode and timestamp_pcode fields to each parameter.
    _pcode_map: Dict[str, Any] = _pcode_class.enum_values
    _num_pcode_name = _pcode_class._enum_size_member_name()
    assert _num_pcode_name is not None, "pcode enum must include the NUM_ size member"

    for param in params:
        param.data["pcode"] = _pcode_map[param.data["param_name"]]
        if param.data["is_timestamp_param"]:
            param.data["timestamp_pcode"] = _pcode_map[_num_pcode_name]
        else:
            param.data["timestamp_pcode"] = _pcode_map[_get_param_ts_name(param)]
    
    # Create the array constant of all parameters.
    all_params_doc = "Array of all parameters for this actuator. Values are ordered such that you can index by pcode."
    all_params = QuillArray(all_params_name, generating_obj, len(params), docstring=all_params_doc)(params)

    # Build the python parameter class. Entries are ordered by pcode, matching all_params.
    _py_params_str = "\n".join(
        _py_param_set_assign_line(param, _pcode_class, all_params_name, generating_class.__name__) for param in params
    )
    py_param_set_code = QuillCode(f"PY_PARAM_SET_CLASS_CODE_{py_param_set_name}", Language.PYTHON, f"""
from feathersdk.utils.feathertypes import Any, Iterator

class {py_param_set_name}:
    \"\"\"DO NOT USE! Use `{py_param_const_name}` instead.\"\"\"

{_py_params_str}

    def __iter__(self) -> Iterator[{generating_class.__name__}[Any]]:
        return (
            param for param in type(self).__dict__.values() if isinstance(param, {generating_class.__name__})
        )
    
    def __len__(self) -> int:
        return sum(1 for _ in self.__iter__())
    
    def __getitem__(self, item: Union[str, int]) -> {generating_class.__name__}[Any]:
        if not hasattr(self, "_lookup_pcode"):
            self._lookup_pcode = {{param.pcode: param for param in self.__iter__()}}
        if not hasattr(self, "_lookup_param_name"):
            self._lookup_param_name = {{param.param_name: param for param in self.__iter__()}}
        
        if isinstance(item, str):
            return self._lookup_param_name[item]
        elif isinstance(item, int):
            return self._lookup_pcode[item]
        else:
            raise ValueError(f"Invalid item type: {{type(item)}}")

{py_param_const_name} = {py_param_set_name}()
\"\"\"Collection of all parameters for `{actuator_name}`-type actuators.\"\"\"
"""
    )

    return params, _pcode_class, all_params, py_param_set_code
