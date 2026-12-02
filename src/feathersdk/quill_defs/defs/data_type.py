from collections import defaultdict

from quill import (
    Language, QuillCode, QuillEnum, UINT8, BOOL, INT8, INT16, INT32, INT64, UINT16, UINT32, UINT64, FLOAT32, FLOAT64,
    QuillDType,
)


class DataType(QuillEnum):
    _DATA_TYPE = UINT8
    U8 = 0
    """The uint8 data type."""
    U16 = 1
    """The uint16 data type."""
    U32 = 2
    """The uint32 data type."""
    U64 = 3
    """The uint64 data type."""
    I8 = 4
    """The int8 data type."""
    I16 = 5
    """The int16 data type."""
    I32 = 6
    """The int32 data type."""
    I64 = 7
    """The int64 data type."""
    F32 = 8
    """The 32-bit float data type."""
    F64 = 9
    """The 64-bit float data type."""
    BOOL = 10
    """The boolean data type."""

_DATA_TYPE = DataType()

_DTYPE_QUILL_TYPES = {
    DataType.U8: UINT8,
    DataType.U16: UINT16,
    DataType.U32: UINT32,
    DataType.U64: UINT64,
    DataType.I8: INT8,
    DataType.I16: INT16,
    DataType.I32: INT32,
    DataType.I64: INT64,
    DataType.F32: FLOAT32,
    DataType.F64: FLOAT64,
    DataType.BOOL: BOOL,
}


def quill_dtype(dtype: int) -> QuillDType:
    """Return the QuillDType for a DataType enum value."""
    return _DTYPE_QUILL_TYPES[dtype]


def _dtype_size_code() -> str:
    """Byte size of a DataType. C returns size_t; C++ returns std::size_t and is noexcept. Unknown values return 0."""
    dtype = DataType()
    by_size: dict[int, list[str]] = defaultdict(list)
    for name, value in dtype.enum_values.items():
        qtype = _DTYPE_QUILL_TYPES.get(value)
        if qtype is None or qtype.size is None:
            continue
        by_size[qtype.size].append(dtype._c_enum_member_name(name))

    cases: list[str] = []
    for size in sorted(by_size):
        for c_name in by_size[size]:
            cases.append(f"        case {c_name}:")
        cases.append(f"            return {size};")
    
    docstring = """Byte size of a DataType item. Returns 0 for an unknown value."""

    return (
        "#ifdef __cplusplus\n"
        "#include <cstddef>\n"
        f"// {docstring}\n"
        "inline std::size_t dtype_size(DataType dtype) noexcept {\n"
        "#else\n"
        "#include <stddef.h>\n"
        f"// {docstring}\n"
        "static inline size_t dtype_size(DataType dtype) {\n"
        "#endif\n"
        "    switch (dtype) {\n"
        + "\n".join(cases)
        + "\n"
        "        default:\n"
        "            return 0;\n"
        "    }\n"
        "}\n"
    )


# Emitted after the DataType enum. Included only in the C qdef.
DTYPE_SIZE = QuillCode("DTYPE_SIZE", Language.C, _dtype_size_code(), priority=-1)