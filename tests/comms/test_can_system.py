import pytest
from feathersdk.comms.can_system import *


def setup_module() -> None:
    """Setup the module."""
    disable_can_interface(list(get_can_links().keys()))


def teardown_module() -> None:
    """Teardown the module."""
    disable_can_interface(list(get_can_links().keys()))


def _get_and_check_can_links() -> Dict[str, Dict[str, Any]]:
    """Ensures that link json info has everything we need."""
    links = get_can_links(include_can=True, include_vcan=True)
    for l in links.values():
        assert "linkinfo" in l and "info_kind" in l["linkinfo"] and l["linkinfo"]["info_kind"] in ["can", "vcan"], f"{l}"
        if l["linkinfo"]["info_kind"] == "can":
            assert "operstate" in l and l["operstate"] in ["UP", "DOWN"], f"Bad operstate: {l}"
            assert "info_data" in l["linkinfo"] and "bittiming" in l["linkinfo"]["info_data"], f"Missing bittiming: {l}"
            assert "bitrate" in l["linkinfo"]["info_data"]["bittiming"], f"Missing bitrate: {l}"
            assert isinstance(l["linkinfo"]["info_data"]["bittiming"]["bitrate"], int), f"Bad bitrate: {l}"
        else:
            assert "flags" in l, f"Missing flags: {l}"
    return links


def test_is_can_link_vcan() -> None:
    assert not is_can_link_vcan({"linkinfo": {"info_kind": "can"}})
    assert is_can_link_vcan({"linkinfo": {"info_kind": "vcan"}})


def test_is_can_link_enabled() -> None:
    assert not is_can_link_enabled({"linkinfo": {"info_kind": "can"}, "operstate": "DOWN", "flags": []})
    assert not is_can_link_enabled({"linkinfo": {"info_kind": "can"}, "operstate": "UNKNOWN", "flags": []})
    assert is_can_link_enabled({"linkinfo": {"info_kind": "can"}, "operstate": "UP", "flags": []})

    assert not is_can_link_enabled({"linkinfo": {"info_kind": "vcan"}, "operstate": "DOWN", "flags": []})
    assert not is_can_link_enabled({"linkinfo": {"info_kind": "vcan"}, "operstate": "UNKNOWN", "flags": []})
    assert not is_can_link_enabled({"linkinfo": {"info_kind": "vcan"}, "operstate": "UP", "flags": []})
    assert not is_can_link_enabled({"linkinfo": {"info_kind": "vcan"}, "operstate": "UP", "flags": ["FLAG"]})
    assert is_can_link_enabled({"linkinfo": {"info_kind": "vcan"}, "operstate": "UP", "flags": ["FLAG", "UP"]})


def test_get_can_links() -> None:
    _get_and_check_can_links()


def _test_enabling(ifaces: list[tuple[str, bool]], expected_vcan: bool) -> None:
    """ifaces: list[tuple[iface_name, is_vcan (when passing to enable_can_interface)]], expected_vcan: bool the ground
       truth about whether the interface is a vCAN"""
    enabled = set()

    def _check_enabled_vcan(iface: str) -> None:
        link = get_can_links()[iface]
        assert is_can_link_enabled(link)
        assert isinstance(get_iface_uid(iface, "can"), int)
        assert get_iface_uid(iface, "can") == link["ifindex"]
        assert iface in get_all_enabled_can_interfaces()

        if expected_vcan:
            assert is_can_link_vcan(link)
            assert iface in get_all_enabled_can_interfaces(include_vcan=True)
            assert iface not in get_all_enabled_can_interfaces(include_vcan=False)
        else:
            assert not is_can_link_vcan(link)
            assert iface in get_all_enabled_can_interfaces(include_vcan=True)
            assert iface in get_all_enabled_can_interfaces(include_vcan=False)
    
    def _check_not_in_can_links_depending_on_expected_vcan(iface: str) -> None:
        if expected_vcan:  # Iface will exist if it is a CAN, and should not already exist if vCAN
            assert iface not in get_can_links()
        else:
            assert iface in get_can_links()

    for iface, is_vcan in ifaces:
        _check_not_in_can_links_depending_on_expected_vcan(iface)
        assert iface not in get_all_enabled_can_interfaces()

        for _ in range(3):
            enable_can_interface(iface, is_vcan=is_vcan)
            _check_enabled_vcan(iface)
        
        disable_can_interface(iface)
        _check_not_in_can_links_depending_on_expected_vcan(iface)
        assert iface not in get_all_enabled_can_interfaces()

        enable_can_interface(iface, is_vcan=is_vcan)
        _check_enabled_vcan(iface)
        enabled.add(iface)
    
    assert len(enabled) == len(ifaces)
    disable_can_interface(list(enabled))

    for iface, _ in ifaces:
        _check_not_in_can_links_depending_on_expected_vcan(iface)
        assert iface not in get_all_enabled_can_interfaces()


def test_on_vcans() -> None:
    """Test the CAN system functions on vCAN interfaces."""
    _test_enabling([("vcan0", True), ("vcan1", None), ("vcan2", True), ("my_vcan_name", True)], expected_vcan=True)

