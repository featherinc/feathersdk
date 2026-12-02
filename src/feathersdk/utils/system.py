import os
import pwd
from pathlib import Path
from shutil import which
from feathersdk.utils.feathertypes import Callable, List, Optional, Union, Literal, UniqueIntEnum, Tuple


__RESET_SYSTEM_FUNCTIONS: List[Callable[[bool], None]] = []

def register_reset_system_function(func: Callable[[bool], None]) -> None:
    """Register a function to be called when trying to fully reset the system, such as after a fork/spawn. Callbacks
       will be called in insertion order."""
    if func not in __RESET_SYSTEM_FUNCTIONS:
        __RESET_SYSTEM_FUNCTIONS.append(func)

def _reset_system(forked: bool) -> None:
    """Function to be called when trying to fully reset the system, such as after a fork/spawn."""
    for func in __RESET_SYSTEM_FUNCTIONS:
        func(forked)

def __reset_on_fork() -> None:
    _reset_system(forked=True)

def __before_fork_warnings() -> None:
    """Warnings to be called before a fork in child process."""
    from feathersdk.logging import warning
    msg = "Forking is not supported in FeatherThreads. You should use `spawn` instead. There may be deadlocks!"
    warning(msg)


os.register_at_fork(before=__before_fork_warnings, after_in_child=__reset_on_fork)


def get_login_user() -> pwd.struct_passwd:
    """Passwd entry for the user who invoked the command (the sudoer when run with sudo)."""
    sudo_user = os.environ.get("SUDO_USER")
    if sudo_user and sudo_user != "root":
        return pwd.getpwnam(sudo_user)
    return pwd.getpwuid(os.getuid())


def get_home_dir() -> Path:
    """Home directory of the current user. Works when the process is running as sudo."""
    return Path(get_login_user().pw_dir)


def chown_tree(path: Path, uid: int, gid: int) -> None:
    """``chown -R`` without following symlinks."""
    os.chown(path, uid, gid, follow_symlinks=False)
    if path.is_symlink() or not path.is_dir():
        return
    for dirpath, dirnames, filenames in os.walk(path, followlinks=False):
        for name in dirnames + filenames:
            os.chown(os.path.join(dirpath, name), uid, gid, follow_symlinks=False)


def chmod_tree(path: Path, mode: int) -> None:
    """Set ``mode`` on ``path`` and everything under it, without following symlinks."""
    os.chmod(path, mode, follow_symlinks=False)
    if path.is_symlink() or not path.is_dir():
        return
    for dirpath, dirnames, filenames in os.walk(path, followlinks=False):
        for name in dirnames + filenames:
            os.chmod(os.path.join(dirpath, name), mode, follow_symlinks=False)


def currently_running_as_root() -> bool:
    """Whether the current process is running as root."""
    return os.geteuid() == 0


def _route_interface(host: str) -> Optional[str]:
    """Interface named by ``ip route get <host>``, or None when no route exists."""
    from feathersdk.utils.featherthreads import FeatherShellProcess
    result = FeatherShellProcess(["ip", "route", "get", host], name="detect_ethernet_iface").start().wait().get_result()
    if result.returncode != 0:
        return None
    
    parts = result.stdout.decode("utf-8").split()
    try:
        return parts[parts.index("dev") + 1]
    except (ValueError, IndexError):
        return None


def _valid_ethernet_interface(entry: Path) -> bool:
    """Whether ``entry`` is an onboard ethernet NIC, excluding wifi, gadget, and virtual devices.

    ``ethernet_interfaces`` also drops names starting with ``usb``.
    """
    resolved = entry.resolve()

    return (
        resolved.is_dir() and
        (resolved / "type").exists() and (resolved / "type").read_text().strip() == "1" and  # Iface type = ARPHRD_ETHER
        not "virtual" in resolved.parts and
        not "gadget" in resolved.parts and
        not (resolved / "wireless").exists() and
        not (resolved / "phy80211").exists()
    )


def ethernet_interfaces() -> List[str]:
    """Onboard ethernet NIC names.

    Excludes USB interfaces whose names start with ``usb``, plus wifi, gadget, and virtual devices.
    """
    return [
        entry.name for entry in sorted(Path("/sys/class/net").iterdir()) 
        if _valid_ethernet_interface(entry) and not entry.name.startswith("usb")
    ]


def detect_ethernet_interface(host: str) -> Union[Literal["lo"], str]:
    """Ethernet NIC that carries traffic to ``host``.

    Uses the route to ``host`` when that device is a physical ethernet NIC. Otherwise uses the only physical ethernet
    NIC on the machine. ``lo`` means ``host`` is local (the emulated Teensy) and coalescing does not apply.
    """
    ethernet = ethernet_interfaces()
    if len(ethernet) == 0:
        raise RuntimeError(f"No ethernet interface found to reach `{host}`.")
    elif len(ethernet) == 1:  # If there is only one ethernet interface, we can assume it's the one we want
        return ethernet[0]

    # Route successfully found
    routed = _route_interface(host)
    if routed is None:
        raise RuntimeError(f"Route to `{host}` failed when detecting ethernet interface.")
    if routed == "lo" or routed in ethernet:
        return routed
    
    raise RuntimeError(f"Could not determine ethernet interface to reach `{host}`. Ifaces: {ethernet}")


def system_package_is_installed(package: str) -> bool:
    """Whether apt reports ``package`` as installed."""
    from feathersdk.utils.featherthreads import FeatherShellProcess
    result = FeatherShellProcess(
        ["dpkg-query", "-W", "-f", "${Status}", package],
    ).start().wait(timeout=30.0).get_result()
    status = result.stdout.decode(errors="replace") if isinstance(result.stdout, bytes) else (result.stdout or "")
    return result.returncode == 0 and status.strip() == "install ok installed"


def ensure_system_package(package: str, allow_install: bool = False) -> None:
    """Ensures that the given system package is installed. If allow_install=True, attempt to install it if it is not."""
    if system_package_is_installed(package):
        return

    if not allow_install:
        raise RuntimeError(f"System package `{package}` is not installed.")

    if not currently_running_as_root():
        raise RuntimeError(
            f"System package `{package}` is not installed. Install it, or re-run as root so it can be installed."
        )

    apt = which("apt-get") or which("apt")
    if apt is None:
        raise RuntimeError(f"Cannot install `{package}`: apt-get and apt are not available.")

    from feathersdk.utils.featherthreads import FeatherShellProcess
    result = FeatherShellProcess([apt, "install", "-y", package]).start().wait(timeout=600.0).get_result()
    if result.returncode != 0:
        stderr = result.stderr.decode(errors="replace") if isinstance(result.stderr, bytes) else result.stderr
        raise RuntimeError(f"Failed to install system package `{package}`: {stderr}")


class SystemBoard(UniqueIntEnum):
    UNKNOWN = 0
    AGX_ORIN = 1
    THOR = 2


def _board_identity() -> Tuple[str, str]:
    """Device-tree model string and compatible list. Both are empty when the files are missing."""
    model = ""
    compatible = ""
    
    for path in (Path("/sys/devices/soc0/machine"), Path("/proc/device-tree/model")):
        try:
            model = path.read_text(errors="replace").replace("\x00", "").strip()
        except OSError:
            continue
        if model:
            break
    
    try:
        raw = Path("/proc/device-tree/compatible").read_bytes().replace(b"\x00", b"\n").decode(errors="replace")
        compatible = raw.lower()
    except OSError:
        pass

    return model.lower(), compatible


def get_system_board() -> SystemBoard:
    """Jetson board this process is running on.

    Thor is Tegra264. AGX Orin is a Tegra234 AGX module (``p3701``). Other boards, including Orin NX and Orin Nano,
    are ``UNKNOWN``.
    """
    model, compatible = _board_identity()
    if "tegra264" in compatible or "thor" in model:
        return SystemBoard.THOR
    # p3701 is the AGX Orin module. tegra234 alone is also Orin NX and Orin Nano.
    if "agx orin" in model or ("tegra234" in compatible and "p3701" in compatible):
        return SystemBoard.AGX_ORIN
    return SystemBoard.UNKNOWN
