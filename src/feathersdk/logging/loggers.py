from collections import deque

from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, Final, abstractmethod, FlushableStream, Any, PathLike, Path, Optional, List, ensure
)
from feathersdk.utils import FeatherShellProcess, Steppable

from .levels import LoggingLevel

if TYPE_CHECKING:
    from .init import LoggingConfig

NEEDS_COMPRESSION_EXTENSION: Final[str] = "needs_compression"
"""The suffix for files that need to be compressed."""

LOG_FILE_NAME: Final[str] = "featherlog.log"
"""The name of the log file."""

LOG_FILE_EXTENSION: Final[str] = LOG_FILE_NAME.split(".")[1]
"""The extension for log files."""


class FeatherLogger:
    """A base class for all feather logging classes."""
    def __init__(self, name: str, config: 'LoggingConfig'):
        self.name = name
        self.config = config
        self.buffer: deque[str] = deque(maxlen=config.logging_buffer_size)
    
    def log(self, msg: str) -> None:
        """Add a message to the logger's buffer, to be flushed at a later time."""
        self.buffer.append(msg)
    
    @abstractmethod
    def flush(self) -> None:
        """Flush the logger's buffer to the output."""


class StreamLogger(FeatherLogger):
    """A logger that writes to an output stream."""
    def __init__(self, name: str, stream: FlushableStream[str], config: 'LoggingConfig'):
        super().__init__(name, config)
        self.stream = stream
    
    def flush(self) -> None:
        """Flush the logger's buffer to the stream."""
        while len(self.buffer) > 0:
            self.stream.write(self.buffer.popleft())
        self.stream.flush()


class ROSLogger(FeatherLogger):
    """A logger that writes to a ROS logger."""
    def __init__(self, name: str, logger: Any, config: 'LoggingConfig'):
        super().__init__(name, config)
        self.logger = logger

    def log(self, msg: str, *, level: LoggingLevel = LoggingLevel.INFO) -> None:
        """Log a message to the ROS logger at ``level``. Defaults to INFO."""
        if level == LoggingLevel.TRACE or level == LoggingLevel.DEBUG:
            self.logger.debug(msg)
        elif level == LoggingLevel.INFO or level == LoggingLevel.NOTICE:
            self.logger.info(msg)
        elif level == LoggingLevel.WARNING:
            self.logger.warning(msg)
        elif level == LoggingLevel.ERROR or level == LoggingLevel.CRITICAL:
            self.logger.error(msg)
        else:
            raise ValueError(f"Invalid logging level: {level}")
    
    def flush(self) -> None:
        """ROS can't flush, hopefully a print's flush triggers it?"""
        print(f"", end='', flush=True)


class FileLoggingSizeChecker(Steppable):
    """Class to check size of log files, compress if needed, and removing oldest files if needed."""
    def __init__(self, file_path: PathLike, config: 'LoggingConfig', mode: int = 0o666):
        super().__init__(1.0 / config.logging_file_size_check_every)  # Switch from seconds to Hz
        self.file_path = Path(file_path)
        self.config = config
        self.mode = mode

        self.compression_process: Optional[FeatherShellProcess] = None
        self.compressing_file: Path = Path("")
        self.post_compression_file: Path = Path("")
        self.compressed_file_idx: int = 0

    def _step_impl(self) -> None:
        """Check the size of the log files, compress if needed, and removing oldest files if needed."""
        if not self.file_path.exists():
            raise FileNotFoundError(f"Log file {self.file_path} does not exist.")

        # After a compression is complete, we need to check if the folder contains too many files
        if self.compression_process is not None and self.compression_process.result_ready():
            self.compression_process.get_result()  # To check exit code
            self.compression_process = None
            self.compressing_file.unlink()
            self._check_folder_size()
        
        # If the file is not too large, we can just return
        if self.file_path.stat().st_size < self.config.max_log_file_size:
            return
        
        # If we are still waiting for compression process to complete, raise an error
        if self.compression_process is not None:
            raise RuntimeError("Still waiting for compression process to complete")
        
        # Do a quick rename of file, then start the compression/cleanup subprocess
        self.compressing_file = self.file_path.with_suffix(f".{NEEDS_COMPRESSION_EXTENSION}")
        self.post_compression_file = self.file_path.with_suffix(f".{self.compressed_file_idx:03d}.gz")
        self.file_path.rename(self.compressing_file)
        self.file_path.touch(mode=self.mode)

        zip_cmd = f"gzip -c {self.compressing_file} > {self.post_compression_file}"
        self.compression_process = FeatherShellProcess(zip_cmd, shell=True).start()
        self.compressed_file_idx += 1
    
    def _check_folder_size(self) -> None:
        """Check the size of the folder and remove oldest files if needed."""
        # Find all files with an extension, then sort by modification time
        all_files = [f for f in self.file_path.parent.iterdir()]
        total_size = sum(f.stat().st_size for f in all_files)
        if total_size <= self.config.max_log_directory_size:
            return
        
        removeable_files = sorted([f for f in all_files if f.suffix == '.gz'], key=lambda f: int(str(f).split('.')[-2]))
        
        # Remove oldest files until the total size is less than the max size
        removed_files: List[Path] = []
        new_size, i = total_size, 0
        while new_size > self.config.max_log_directory_size and i < len(removeable_files):
            removed_files.append(removeable_files[i])
            new_size -= removeable_files[i].stat().st_size
            removeable_files[i].unlink()
            i += 1
        
        from feathersdk.logging import info  # circular import
        info(f"Removed {len(removed_files)} files from {self.file_path.parent} to bring it under "
             f"{self.config.max_log_directory_size} bytes: {[f.resolve() for f in removed_files]}")


class FileLogger(FeatherLogger):
    """A logger that writes to a file."""
    def __init__(self, name: str, file_path: PathLike, config: 'LoggingConfig', mode: int = 0o666):
        super().__init__(name, config)
        self.file_path = Path(file_path)
        self.filesize_checker = FileLoggingSizeChecker(self.file_path, config, mode=mode)

        if not self.file_path.exists():
            self.file_path.touch(mode=mode)

    def flush(self) -> None:
        """Flush the logger's buffer to the file."""
        with open(self.file_path, "a") as f:
            while len(self.buffer) > 0:
                f.write(ensure(self.buffer.popleft()))
            f.flush()
        
        self.filesize_checker.step()
