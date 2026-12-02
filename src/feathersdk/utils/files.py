import tempfile
from .feathertypes import PathLike, Literal, Optional, Path, Union, Iterable, Self, ExceptionTypeHint, TracebackType



class _ThreadSafeFileWriter:
    """A context manager for thread-safe file writing.

    Writes to a temporary file, then atomically renames it to the given file path on exit of context manager.

    Args:
        file_path: The path to the file to write to.
        mode: The write mode to open the file in.
        perms: The permissions to set on the final file. Should be a value between 0o000 and 0o777.
    """
    def __init__(self, file_path: PathLike, mode: Literal["w", "wb"], perms: Optional[int] = None):
        if mode not in ["w", "wb"]:
            raise ValueError(f"Invalid mode `{mode}` for thread_safe_file_write. Can only be `w` or `wb`.")
        if perms is not None and perms > 0o777:
            raise ValueError(f"Invalid permissions octal `{perms:o}`. Must be between 0o000 and 0o777.")

        self.file_path = Path(file_path)
        self.temp_path = Path(tempfile.NamedTemporaryFile(mode=mode, delete=False).name)
        self._opened_tmp = open(self.temp_path, mode)

        self.mode = mode
        self.perms = perms
    
    def write(self, data: Union[str, bytes]) -> None:
        self._opened_tmp.write(data)
    
    def writelines(self, lines: Iterable[Union[str, bytes]]) -> None:
        self._opened_tmp.writelines(lines)
    
    def close(self) -> None:
        self._opened_tmp.close()
        self.temp_path.rename(self.file_path)
        if self.perms is not None:
            self.file_path.chmod(self.perms)
    
    def __enter__(self) -> Self:
        return self
    
    def __exit__(
        self, exc_type: Optional[ExceptionTypeHint], exc: Optional[BaseException], tb: Optional[TracebackType]
    ) -> Literal[False]:
        self.close()
        return False


thread_safe_file_writer = _ThreadSafeFileWriter
