"""Configure the Jetson ethernet link used to reach the Teensy.

Probe the onboard ethernet port. A DHCP server already there leaves the Jetson as a client. Otherwise the
Jetson becomes the DHCP server. NetworkManager stores that profile and brings it back after reboot.
"""

import os
import re
import signal
import subprocess
from contextlib import suppress
from pathlib import Path
from shutil import which

from feathersdk.cli import print_cli
from feathersdk.utils.featherthreads import CompletedShellProcess, FeatherShellProcess
from feathersdk.utils.feathertypes import List
from feathersdk.utils.system import currently_running_as_root, ensure_system_package, ethernet_interfaces


_TEENSY_DIR = Path(__file__).resolve().parents[1] / "robot" / "comms" / "teensy"
_PROBE_TIMEOUT = 4
_OFFER_FROM = re.compile(r"(?:from|dhcp-server-identifier)\s+(\d+\.\d+\.\d+\.\d+)")


def _run(args: List[str], timeout: float, root: bool = False) -> CompletedShellProcess:
    if root and not currently_running_as_root():
        args = ["sudo", *args]
    return FeatherShellProcess(args).start().wait(timeout=timeout).get_result()


def _output(result: CompletedShellProcess) -> str:
    parts = []
    for blob in (result.stdout, result.stderr):
        if isinstance(blob, bytes):
            parts.append(blob.decode("utf-8", errors="replace"))
    return "\n".join(parts)


def _kill_probe_dhclients() -> None:
    """Stop probe dhclients left behind when a previous run was killed."""
    # Brackets keep this pgrep command from matching itself.
    found = subprocess.run(["pgrep", "-f", "[f]eathercli-dhclient-probe"], capture_output=True, text=True)
    for line in found.stdout.split():
        with suppress(ProcessLookupError, PermissionError, ValueError):
            os.kill(int(line), signal.SIGKILL)


def _dhcp_server_present(iface: str) -> bool:
    """Whether a DHCP server other than this Jetson answers on ``iface``.

    The NIC is unmanaged during the probe so this machine's own DHCP server cannot answer it. No link,
    or no answer, means the Jetson should serve DHCP and wait for a Teensy.
    """
    listed = _run(["ip", "-4", "-o", "addr", "show"], 10.0)
    if listed.returncode != 0:
        raise RuntimeError(f"Failed to list local IPv4 addresses.\n{_output(listed)}")
    local = set(re.findall(r"\binet (\d+\.\d+\.\d+\.\d+)/", _output(listed)))

    # Failure is ignored: NetworkManager may not be running. The make targets mark the device managed.
    _run(["nmcli", "device", "set", iface, "managed", "no"], 15.0, root=True)
    _kill_probe_dhclients()
    stamp = os.getpid()
    lease = f"/tmp/feathercli-dhclient-probe-{stamp}.leases"
    conf = f"/tmp/feathercli-dhclient-probe-{stamp}.conf"
    proc = None
    try:
        Path(conf).write_text(f"timeout {_PROBE_TIMEOUT};\ninitial-interval 1;\nbackoff-cutoff 2;\n")
        link = _run(["ip", "link", "set", iface, "up"], 15.0, root=True)
        if link.returncode != 0:
            raise RuntimeError(f"Failed to bring {iface} up before the DHCP probe.\n{_output(link)}")
        try:
            if Path(f"/sys/class/net/{iface}/carrier").read_text().strip() != "1":
                return False
        except OSError:
            return False

        # No -d: on a lease the parent exits 0 and a child keeps running. -1 exits 2 when nobody answers.
        # -sf /bin/true so the offered address is not installed on this machine.
        dhclient = which("dhclient") or "/usr/sbin/dhclient"
        cmd = [dhclient, "-4", "-1", "-v", "-cf", conf, "--no-pid", "-lf", lease, "-sf", "/bin/true", iface]
        if not currently_running_as_root():
            cmd = ["sudo", *cmd]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
        try:
            stdout, stderr = proc.communicate(timeout=_PROBE_TIMEOUT + 8)
        except subprocess.TimeoutExpired:
            with suppress(ProcessLookupError):
                os.killpg(proc.pid, signal.SIGKILL)
            stdout, stderr = proc.communicate()

        text = "\n".join(blob.decode("utf-8", errors="replace") for blob in (stdout, stderr) if blob)
        with suppress(OSError):
            text += "\n" + Path(lease).read_text(errors="replace")
        # "No DHCPOFFERS received" contains the letters DHCPOFFER. Only an offer address counts.
        servers = [ip for ip in _OFFER_FROM.findall(text) if ip not in local]
        if servers:
            return True
        lowered = text.lower()
        if (
            proc.returncode in (0, 2, -signal.SIGKILL)
            or "no dhcpoffers" in lowered
            or "no link" in lowered
            or "no broadcast interfaces" in lowered
        ):
            return False
        raise RuntimeError(f"dhclient failed while probing {iface} (exit {proc.returncode}).\n{text}")
    finally:
        if proc is not None and proc.poll() is None:
            with suppress(ProcessLookupError):
                os.killpg(proc.pid, signal.SIGKILL)
            with suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=5)
        _kill_probe_dhclients()
        _run(["rm", "-f", lease, conf], 10.0, root=True)
        _run(["nmcli", "device", "set", iface, "managed", "yes"], 15.0, root=True)


def _make(target: str, iface: str) -> None:
    print_cli(f"Running make {target}")
    result = _run(["make", "-C", str(_TEENSY_DIR), target, f"IFACE={iface}"], 180.0)
    if result.returncode != 0:
        raise RuntimeError(f"make {target} failed with exit code {result.returncode}.\n{_output(result)}")


def setup_ethernet() -> int:
    """Leave the ethernet port as a DHCP client, or make the Jetson the DHCP server for a direct Teensy."""
    ifaces = ethernet_interfaces()
    if len(ifaces) != 1:
        found = ", ".join(ifaces) if ifaces else "none"
        raise RuntimeError(f"Expected one ethernet NIC, found: {found}.")
    iface = ifaces[0]

    ensure_system_package("isc-dhcp-client", allow_install=currently_running_as_root())
    if _dhcp_server_present(iface):
        print_cli(f"DHCP server detected on {iface}. Leaving the Jetson as a DHCP client.")
        _make("setup-ethernet-clear", iface)
    else:
        print_cli(f"No external DHCP server on {iface}. The Jetson will serve DHCP for the Teensy.")
        _make("setup-ethernet-server", iface)
    return 0
