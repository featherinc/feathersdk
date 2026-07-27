from feathersdk.utils.feathertypes import Any, Optional, Union, Literal, List, Dict
from feathersdk.utils import transform_error, try_log_exc, FeatherShellProcess
import json
import socket


# Default timeout in seconds for system commands to prevent hanging.
DEFAULT_TIMEOUT = 5.0


class CanSystemError(Exception):
    """Error raised when a system error occurs."""


def _run_can_system_cmd(command: Union[str, list[str]], requires_sudo: bool = False, timeout: float = 2.0) -> str:
    """Run a system command for something involving CAN setup and return the stdout result."""
    with transform_error(Exception, CanSystemError, f"Could not start CAN system command \"{' '.join(command)}\""):
        proc = FeatherShellProcess(command=command, requires_sudo=requires_sudo).start()
    with transform_error(TimeoutError, CanSystemError, f"System command timed out: \"{' '.join(command)}\""):
        proc.wait(timeout=timeout)
    with transform_error(Exception, CanSystemError, f"System command failed: \"{' '.join(command)}\""):
        result = proc.get_result().assert_success()
    return result.stdout.decode("utf-8")


def is_can_link_vcan(link: Dict[str, Any]) -> bool:
    """Check if a CAN/vCAN link is a vCAN interface. Assumes `link` is a CAN/vCAN link."""
    try:
        return link["linkinfo"]["info_kind"] == "vcan"
    except KeyError:
        raise CanSystemError(f"Link {link} is not a CAN/vCAN link")


def is_can_link_enabled(link: Dict[str, Any]) -> bool:
    """Check if a CAN/vCAN link is enabled. Assumes `link` is a CAN/vCAN link."""
    is_vcan = is_can_link_vcan(link)
    return (not is_vcan and link["operstate"] == "UP") or (is_vcan and "UP" in link["flags"])


def get_can_links(include_can: bool = True, include_vcan: bool = True, timeout: float = 2) -> Dict[str, Dict[str, Any]]:
    """Return a dictionary of JSON records for CAN/vCAN interfaces, keyed by interface name."""
    cmd = ["ip", "-details", "-json", "link", "show", "type"]
    data = [
        *json.loads(_run_can_system_cmd(command=[*cmd, "can"], timeout=timeout)),
        *json.loads(_run_can_system_cmd(command=[*cmd, "vcan"], timeout=timeout))
    ]
    result = {}
    for link in data:
        try:
            if (include_can and not is_can_link_vcan(link)) or (include_vcan and is_can_link_vcan(link)):
                result[link['ifname']] = link
        except CanSystemError:
            pass  # skip interfaces lacking linkinfo (not yet configured with a bitrate)
    return result


def enable_can_interface(
    interface: Union[str, List[str]], 
    bitrate: int = 1_000_000, 
    is_vcan: Optional[bool] = None, 
    timeout: float = 2.0,
    _links: Optional[Dict[str, Any]] = None,
) -> None:
    """Enable a CAN interface or multiple interfaces.
    
    For a "can" interface:
    - If it doesn't exist, raise an error
    - If it exists but is down, enable it
    - If it exists and is up, make sure the bitrate is correct. Raise an error if it is not.

    For a "vcan" interface:
    - If it doesn't exist, create it
    - If it exists but is down, enable it
    - Bitrate is ignored

    Args:
        interface: The interface to enable. Can be a single interface or a list of interfaces.
        bitrate: The bitrate to set for the interface. Only used for CAN interfaces, ignored for vCAN interfaces.
        is_vcan: Whether the interface is a vCAN interface. If not provided, will be inferred from the interface type
            if it already exists, or the interface name if it doesn't. If provided and `interface` is a list, then
            this will apply to all interfaces in the list.
        timeout: The timeout for any shell commands to run.
        _links: Internal use only. A list of dictionaries of CAN/vCAN links, keyed by interface name.
    """
    _links = get_can_links(include_can=True, include_vcan=True, timeout=timeout) if _links is None else _links

    if isinstance(interface, (list, tuple)):
        for iface in interface:
            enable_can_interface(iface, bitrate=bitrate, is_vcan=is_vcan, timeout=timeout, _links=_links)
        return
    
    # Check if the interface already exists
    if interface in _links:
        if is_vcan is not None:  # If we know the type, check that it matches
            if is_vcan and not is_can_link_vcan(_links[interface]):
                raise ValueError(f"Can interface \"{interface}\" exists but is not a vCAN interface")
            elif not is_vcan and is_can_link_vcan(_links[interface]):
                raise ValueError(f"Can interface \"{interface}\" exists but is not a CAN interface")

        # Enable the interface if it's not enabled
        if not is_can_link_enabled(_links[interface]):
            _enable_can_or_vcan_interface(interface, timeout=timeout)
        
        # For CANs, ensure the bitrate is correct
        if not is_can_link_vcan(_links[interface]):
            if int(_links[interface]['linkinfo']['info_data']['bittiming']['bitrate']) != bitrate:
                raise CanSystemError(f"Can interface \"{interface}\" exists but has incorrect bitrate")
    
    # Otherwise, we need to create the interface and enable it if it's a vCAN interface
    elif (is_vcan is not None and is_vcan) or (is_vcan is None and interface.startswith("vcan")):
        cmd = ["ip", "link", "add", "dev", interface, "type", "vcan"]
        _run_can_system_cmd(command=cmd, requires_sudo=True, timeout=timeout)

        # Ensure it exists and enable it
        if interface not in get_can_links(include_can=True, include_vcan=True, timeout=timeout):
            raise CanSystemError(f"Failed to create vCAN interface \"{interface}\"")
        _enable_can_or_vcan_interface(interface, timeout=timeout)
    
    # Otherwise the CAN interface doesn't exist, raise an error
    else:
        raise CanSystemError(f"Can interface \"{interface}\" not found")


def _enable_can_or_vcan_interface(interface: str, timeout: float = 2.0) -> None:
    """Helper function to enable a CAN or vCAN interface. Runs "sudo ip link set <interface> up", and checks it's up"""
    _run_can_system_cmd(command=["ip", "link", "set", interface, "up"], requires_sudo=True, timeout=timeout)
    if not is_can_link_enabled(get_can_links(include_can=True, include_vcan=True, timeout=timeout)[interface]):
        raise CanSystemError(f"Failed to enable interface \"{interface}\"")


def get_can_link_bitrate(link: Dict[str, Any]) -> int:
    """Get the bitrate of a CAN link. Assumes `link` is a CAN link."""
    return int(link['linkinfo']['info_data']['bittiming']['bitrate'])


def get_iface_uid(interface: str, iface_type: Literal["can", "canopen", "ip"]) -> int:
    """Return the unique identifier of an interface.
    
    For CAN/vCAN interfaces, returns the unique identifier of the interface (which will change even if the interface is
    deleted and recreated with the same name). For ip addresses, returns integer value created by removing all '.'s and
    the ':' from the ip address.
    """
    with transform_error(Exception, CanSystemError, f"Could not get uid for \"{interface}\" of type \"{iface_type}\""):
        if iface_type in ["can", "canopen"]:
            return socket.if_nametoindex(interface)
        elif iface_type == "ip":
            return int(interface.replace(".", "").replace(":", ""))


def get_all_enabled_can_interfaces(include_vcan: bool = True, timeout: float = 2.0) -> List[str]:
    """Return a list of all enabled CAN/vCAN interfaces."""
    links = get_can_links(include_vcan=include_vcan, timeout=timeout)
    return [iface for iface, link in links.items() if is_can_link_enabled(link)]


def disable_can_interface(interface: Union[str, List[str]], timeout: float = 2.0) -> None:
    """Disable a CAN/vCAN interface. Sets CANs down, and deletes vCANs."""
    for iface in ([interface] if isinstance(interface, str) else interface):
        with try_log_exc(msg=f"Error disabling CAN interface {iface}"):
            if not iface in get_can_links(include_can=True, include_vcan=True, timeout=timeout):
                raise CanSystemError(f"Unknown CAN/vCAN interface: {iface}")
            _disable_can_or_vcan_interface(iface, timeout=timeout)


def _disable_can_or_vcan_interface(interface: str, timeout: float = 2.0) -> None:
    """Helper function to disable a CAN or vCAN interface. Brings CANs down, and deletes vCANs."""
    if is_can_link_vcan(get_can_links(include_vcan=True, timeout=timeout)[interface]):
        _run_can_system_cmd(command=["ip", "link", "delete", interface], requires_sudo=True, timeout=timeout)
        if interface in get_can_links(include_vcan=True, timeout=timeout):
            raise CanSystemError(f"Failed to delete vCAN interface \"{interface}\"")
    else:
        _run_can_system_cmd(command=["ip", "link", "set", interface, "down"], requires_sudo=True, timeout=timeout)
        if is_can_link_enabled(get_can_links(include_can=True, timeout=timeout)[interface]):
            raise CanSystemError(f"Failed to disable CAN interface \"{interface}\"")


def maybe_enable_all_can_interfaces(timeout: float = 2.0) -> List[str]:
    """Attempt to enable all CAN (not vCAN) interfaces. Returns a list of interfaces that were enabled."""
    enabled_ifaces: List[str] = []
    _links = get_can_links(include_can=True, include_vcan=False, timeout=timeout)
    
    for iface in _links.keys():
        try:
            enable_can_interface(iface, bitrate=1_000_000, _links=_links)
            enabled_ifaces.append(iface)
        except Exception as e:
            pass
    
    return enabled_ifaces
