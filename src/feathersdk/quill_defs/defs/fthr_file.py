from quill import INT64, UINT8, UINT16, UINT64, QuillArray, QuillConstant, QuillEnum, QuillPackedStruct, CONST_STRING


FTHR_MAGIC = QuillConstant("FTHR_MAGIC", CONST_STRING, "FTHR", "4-byte magic 'FTHR', designating a .fthr file.")


class FthrFileFormat(QuillEnum):
    """Determines the format of the data in the file."""
    _DATA_TYPE = UINT8
    FIXED = 0
    """Fixed-size records."""
    VARIABLE = 1
    """Variable-size records in blocks."""

_FTHR_FILE_FORMAT = FthrFileFormat()


class FthrFileClosedSafely(QuillEnum):
    """Indicates whether the file was closed cleanly."""
    _DATA_TYPE = UINT8
    TORN = 0
    """The last record or block may be torn."""
    CLEAN = 1
    """The file was closed cleanly."""

_FTHR_FILE_CLOSED_SAFELY = FthrFileClosedSafely()


class FthrFileHeader(QuillPackedStruct):
    """256-byte header at the start of a .fthr file."""
    magic = QuillArray("magic", UINT8, 4)
    """4-byte magic 'FTHR'."""
    version_major = UINT16
    """File format major version."""
    version_minor = UINT16
    """File format minor version."""
    version_micro = UINT16
    """File format micro version."""
    version_patch = UINT16
    """File format patch version."""
    data_name = QuillArray("data_name", UINT8, 32)
    """Null-terminated name of the data in this file. At most 31 bytes."""
    file_format = _FTHR_FILE_FORMAT
    """0: fixed-size records. 1: variable-size records in blocks."""
    chunk_size = UINT64
    """Record size when file_format is 0. Block size when file_format is 1."""
    closed_safely = _FTHR_FILE_CLOSED_SAFELY
    """0: the last record or block may be torn. 1: the file was closed cleanly."""
    reserved = QuillArray("reserved", UINT8, 202)
    """Padding to 256 bytes."""

_FTHR_FILE_HEADER = FthrFileHeader()
assert _FTHR_FILE_HEADER.size == 256, "fthr file header must be 256 bytes"


class FthrBlockHeader(QuillPackedStruct):
    """128-byte header at the start of one variable-size block."""
    num_items = INT64
    """-1 while the block is open. >= 0 once the block is sealed."""
    block_idx = UINT64
    """Monotonic block index. Never reused when the ring wraps."""
    reserved = QuillArray("reserved", UINT8, 112)
    """Padding to 128 bytes."""

_FTHR_BLOCK_HEADER = FthrBlockHeader()
assert _FTHR_BLOCK_HEADER.size == 128, "fthr block header must be 128 bytes"
