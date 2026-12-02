"""Print a short summary of the machine running ``feathercli``."""

import os
import platform
import re
from datetime import datetime
from pathlib import Path
from shutil import disk_usage

from feathersdk import __version__
from feathersdk.cli import print_cli
from feathersdk.utils.feathertypes import Dict, Optional
from feathersdk.utils.system import SystemBoard, ethernet_interfaces, get_system_board


def _read(path: str) -> str:
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return ""


def _ubuntu_version() -> str:
    """Ubuntu ``VERSION`` from ``/etc/os-release``, or ``N/A`` when this is not Ubuntu."""
    fields: Dict[str, str] = {}
    for line in _read("/etc/os-release").splitlines():
        if "=" not in line or line.startswith("#"):
            continue
        key, value = line.split("=", 1)
        fields[key.strip()] = value.strip().strip("\"'")
    if fields.get("ID", "").lower() != "ubuntu":
        return "N/A"
    version = fields.get("VERSION") or fields.get("VERSION_ID") or ""
    return version.split(" (", 1)[0] or "N/A"


# L4T release from ``/etc/nv_tegra_release`` to the JetPack version NVIDIA shipped with it.
_L4T_TO_JETPACK = {
    "39.2.1": "7.2.1", "39.2.0": "7.2", "38.4.0": "7.1",
    "36.5.2": "6.2.3", "36.5.0": "6.2.2", "36.4.4": "6.2.1", "36.4.3": "6.2", "36.4.0": "6.1",
    "36.3.0": "6.0", "36.2.0": "6.0 DP", "35.6.0": "5.1.4", "35.5.0": "5.1.3", "35.4.1": "5.1.2",
    "35.3.1": "5.1.1", "35.2.1": "5.1", "35.1.0": "5.0.2",
}


def _l4t_release() -> Optional[str]:
    """``36.4.4`` from ``/etc/nv_tegra_release``, or None when it is missing."""
    match = re.search(r"R(\d+)\s+\(release\),\s*REVISION:\s*([0-9.]+)", _read("/etc/nv_tegra_release"))
    if match is None:
        return None
    return f"{match.group(1)}.{match.group(2)}"


def _l4t_jetpack() -> str:
    """``36.4.4/6.2.1`` from ``/etc/nv_tegra_release``. Either side is ``N/A`` when it is missing."""
    l4t = _l4t_release()
    if l4t is None:
        return "N/A/N/A"
    return f"{l4t}/{_L4T_TO_JETPACK.get(l4t, 'N/A')}"


def _memory_gb() -> str:
    for line in _read("/proc/meminfo").splitlines():
        if line.startswith("MemTotal:"):
            return f"{int(line.split()[1]) / 1024 ** 2:.1f}"
    return "unknown"


def _board_type() -> str:
    """``agx orin``, ``thor``, ``virtual machine``, ``desktop``, or ``unknown``."""
    board = get_system_board()
    if board == SystemBoard.AGX_ORIN:
        return "agx orin"
    if board == SystemBoard.THOR:
        return "thor"
    if platform.system() != "Linux":
        return "unknown"

    model = _read("/proc/device-tree/model").replace("\x00", " ").lower()
    compatible = _read("/proc/device-tree/compatible").replace("\x00", " ").lower()
    if "tegra" in model + compatible or "jetson" in model:
        return "unknown"

    dmi = (_read("/sys/class/dmi/id/sys_vendor") + _read("/sys/class/dmi/id/product_name")).lower()
    vm = ("qemu", "kvm", "vmware", "virtualbox", "virtual machine")
    if "hypervisor" in _read("/proc/cpuinfo").lower().split() or any(name in dmi for name in vm):
        return "virtual machine"
    if platform.machine().lower() in ("x86_64", "amd64"):
        return "desktop"
    return "unknown"


def _mac_address() -> str:
    """MAC of the onboard ethernet NIC, or ``unknown`` when there isn't one."""
    try:
        names = ethernet_interfaces()
    except OSError:
        return "unknown"
    for name in names:
        mac = _read(f"/sys/class/net/{name}/address").strip()
        if mac and mac != "00:00:00:00:00:00":
            return mac
    return "unknown"


def _can_interfaces() -> str:
    """``can0 [UP], can1 [DOWN]``, or ``N/A`` when the machine has no CAN interfaces."""
    try:
        names = sorted(os.listdir("/sys/class/net"))
    except OSError:
        return "N/A"
    rows = []
    for name in names:
        if _read(f"/sys/class/net/{name}/type").strip() != "280":  # ARPHRD_CAN
            continue
        state = _read(f"/sys/class/net/{name}/operstate").strip().upper() or "DOWN"
        rows.append(f"{name} [{state}]")
    return ", ".join(rows) or "N/A"


def _kernel_type() -> str:
    """``preempt-rt``, ``preempt``, or ``standard``."""
    version = os.uname().version.upper()
    if _read("/sys/kernel/realtime").strip() == "1" or "PREEMPT_RT" in version or "PREEMPT RT" in version:
        return "preempt-rt"
    if "PREEMPT" in version:
        return "preempt"
    return "standard"


def _disk_usage() -> str:
    """Physical disks larger than 10 MiB, as ``name used / total GiB``."""
    try:
        names = sorted(os.listdir("/sys/block"))
    except OSError:
        return "unknown"

    mounts: Dict[str, str] = {}
    for line in _read("/proc/mounts").splitlines():
        fields = line.split()
        if len(fields) >= 2 and fields[0].startswith("/dev/"):
            mounts.setdefault(fields[0][len("/dev/"):], fields[1])

    rows = []
    for name in names:
        path = f"/sys/block/{name}"
        try:
            if "/virtual/" in os.readlink(path):
                continue
            total = int(_read(f"{path}/size")) * 512
        except (OSError, ValueError):
            continue
        if total <= 10 * 1024 ** 2:
            continue
        used = 0
        for dev, mount in mounts.items():
            if dev != name and not _read(f"{path}/{dev}/partition").strip():
                continue
            try:
                used += disk_usage(mount).used
            except OSError:
                continue
        rows.append(f"{name} {used / 1024 ** 3:.1f} / {total / 1024 ** 3:.1f} GiB")
    return ", ".join(rows) or "unknown"


def run_system_specs() -> int:
    """Print date, SDK, Ubuntu, L4T/JetPack, board, kernel, MAC, CAN, CPU count, memory, and disks."""
    cpus = os.cpu_count()
    rows = (
        ("date", datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S %z")),
        ("feathersdk", __version__),
        ("ubuntu", _ubuntu_version()),
        ("L4T/Jetpack", _l4t_jetpack()),
        ("board_type", _board_type()),
        ("kernel_type", _kernel_type()),
        ("mac", _mac_address()),
        ("can interfaces", _can_interfaces()),
        ("cpus", str(cpus) if cpus is not None else "unknown"),
        ("memory_gb", _memory_gb()),
        ("disks", _disk_usage()),
    )
    for key, value in rows:
        print_cli(f"{key}: {value}")
    return 0
