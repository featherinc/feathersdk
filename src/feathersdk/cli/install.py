"""Install Feather onto the system.

Copies the configs for a given robot revision into a destination directory
(default ``/feathersys/configs``) and can download that revision's URDF into
``/feathersys/urdf``. Can also install the toolchain that builds Teensy firmware,
the ZED SDK for this JetPack version, and hold ``nvidia-l4t-*`` packages so apt
will not upgrade them.
"""

import os
import shlex
import subprocess
import tempfile
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from pathlib import Path, PurePosixPath
from shutil import copyfileobj, copytree, move, rmtree

from feathersdk.utils.constants import (
    _set_in_configs, get_root_feather_path, get_configs_dir, get_urdf_dir, set_root_feather_path,
    get_robot_config_path,
)
from feathersdk.utils.feathertypes import List, Optional, Tuple, Union, ensure
from feathersdk.configs import load_configs
from feathersdk.utils.featherthreads import FeatherShellProcess
from feathersdk.utils.system import get_login_user, chown_tree, get_home_dir, currently_running_as_root, \
    ensure_system_package, chmod_tree
from feathersdk.cli import print_cli
from feathersdk.cli.system_specs import _L4T_TO_JETPACK, _l4t_release


_USER_CONFIGS_DIR = Path(__file__).resolve().parent.parent / "configs" / "user_configs"

AVAILABLE_VERSIONS = sorted(p.name for p in _USER_CONFIGS_DIR.iterdir() if p.is_dir())
"""The available versions of the Feather robot configs."""

_SYSTEM_PACKAGES = [
    'make', 'libnss-mdns', 'build-essential', 'isc-dhcp-client', 'wget', 'curl', 'bzip2', 'ethtool', 'iproute2',
    'zstd',
]
"""The system packages that are required for Feather to work.

``isc-dhcp-client`` provides ``dhclient``, used to see whether the ethernet port already has a DHCP server.
``ethtool`` is run on every Teensy connect to check the NIC settings. ``iproute2`` provides ``ip``, used to find the
ethernet interface the Teensy is on. ``zstd`` unpacks the ZED SDK installer and is installed before that installer runs.
"""

_URDF_BASE_URL = "https://storage.googleapis.com/featherrobotics-urdfs"
"""Public base URL for versioned URDF zip files (``urdfs/<version>.zip``)."""

_REQUIRED_URDF_FILES: Tuple[str, ...] = (
    # Relative paths inside the installed URDF directory. Left empty until the required set is chosen.
)
"""Files that must exist under the URDF directory for an install to verify."""

_TEENSY_DIR = Path(__file__).resolve().parent.parent / "robot" / "comms" / "teensy"

_ZED_SDK_URLS = {
    "6.1": "https://download.stereolabs.com/zedsdk/5.6/l4t36.4/jetsons",
    "6.2": "https://download.stereolabs.com/zedsdk/5.6/l4t36.4/jetsons",
    "6.2.2": "https://download.stereolabs.com/zedsdk/5.6/l4t36.5/jetsons",
    "7.1": "https://download.stereolabs.com/zedsdk/5.6/l4t38.4/jetsons",
    "7.2": "https://download.stereolabs.com/zedsdk/5.6/l4t39.2/jetsons",
}
"""JetPack version to ZED SDK installer URL.

A key covers that release and later versions in the same ``major.minor`` line, up to the next key.
``6.2`` covers ``6.2.0`` and ``6.2.1``. ``6.2.2`` covers ``6.2.2`` and later ``6.2.*``. ``6.1`` covers every ``6.1.*``.
"""

_ZED_SDK_DOWNLOAD_DIR = Path("/tmp")

_ZED_ROOT = Path("/usr/local/zed")
"""Installed ZED SDK. Its ``get_python_api.py`` is run inside the ``feathersdk`` conda env when this exists."""


def _check_for_overwrite(install_configs: bool, install_urdf: bool) -> None:
    """Raises an error if any destination files or directories already exist."""
    if install_configs and get_configs_dir().exists():
        raise FileExistsError(f"Destination configs directory {get_configs_dir()} exists. Use --force to overwrite.")
    if install_urdf and get_urdf_dir().exists():
        raise FileExistsError(f"Destination URDF directory {get_urdf_dir()} exists. Use --force to overwrite.")


def _copy_configs(version: str) -> None:
    """Copies the configs for the given version to the destination directory."""
    conf_dir = get_configs_dir()
    if conf_dir.exists():
        if conf_dir.is_dir():
            rmtree(conf_dir)
        else:
            conf_dir.unlink()

    copytree(_USER_CONFIGS_DIR / version, conf_dir)
    chmod_tree(conf_dir, 0o777)


def _shell_rc_paths() -> List[Path]:
    """Shell startup files that should source conda: ``.bashrc``, plus ``.zshrc`` for zsh users.

    ``.zshrc`` is included when it already exists or the login user's shell is zsh, since zsh never reads ``.bashrc``.
    """
    home = get_home_dir()
    paths = [home / ".bashrc"]
    if (home / ".zshrc").exists() or os.path.basename(get_login_user().pw_shell) == "zsh":
        paths.append(home / ".zshrc")
    return paths


def _ensure_shell_rcs_source_conda(conda_sh: Path) -> None:
    """Append a source of ``conda.sh`` to each of ``_shell_rc_paths()`` that does not already have it."""
    source_line = f". {conda_sh}"

    for rc_path in _shell_rc_paths():
        existed = rc_path.exists()
        existing = rc_path.read_text() if existed else ""
        if source_line in existing:
            continue

        with open(rc_path, "a") as f:
            f.write(f"\n{source_line}\n")

        # A file created while sudo'd as root would otherwise belong to root.
        if not existed and currently_running_as_root():
            os.chown(rc_path, get_login_user().pw_uid, get_login_user().pw_gid)


def _install_conda() -> None:
    """Install Archiconda into the login user's home if it is not already present.

    Also creates a ``feathersdk`` env when missing and pip-installs the latest ``feathersdk[all]`` into it.
    When ``/usr/local/zed`` exists, installs the ZED Python API into that env.
    """
    output_dir = get_home_dir() / "archiconda3"
    conda_sh = output_dir / "etc" / "profile.d" / "conda.sh"
    env_python = output_dir / "envs" / "feathersdk" / "bin" / "python"

    # If conda is already installed, skip the download.
    if output_dir.exists():
        print_cli(f"Conda already installed at {output_dir}, skipping download.")
    else:
        # Otherwise, download and install it.
        temp_sh_file = "/tmp/archiconda.sh"
        conda_url = "https://github.com/Archiconda/build-tools/releases/download/0.2.3/Archiconda3-0.2.3-Linux-aarch64.sh"
        cmd = (
            f"wget --quiet -O {shlex.quote(temp_sh_file)} {shlex.quote(conda_url)} && "
            f"sh {shlex.quote(temp_sh_file)} -b -p {shlex.quote(str(output_dir))}"
        )
        print_cli(f"Installing conda to {output_dir} ...")
        result = FeatherShellProcess(cmd, shell=True).start().wait(timeout=600.0).get_result()
        if result.returncode != 0:
            stderr = result.stderr.decode(errors="replace") if isinstance(result.stderr, bytes) else result.stderr
            raise RuntimeError(f"Failed to install conda: {stderr}")
        print_cli("Conda installed.")
    _ensure_shell_rcs_source_conda(conda_sh)

    commands = []
    if not env_python.exists():
        print_cli("Creating conda environment feathersdk ...")
        commands.append(
            f"{shlex.quote(str(output_dir / 'bin' / 'conda'))} create -y -n feathersdk -c conda-forge python=3.11"
        )
    print_cli("Installing the latest feathersdk[all] into conda environment feathersdk ...")
    commands.append(f"{shlex.quote(str(env_python))} -m pip install --upgrade {shlex.quote('feathersdk[all]')}")
    for cmd in commands:
        result = FeatherShellProcess(cmd, shell=True).start().wait(timeout=600.0).get_result()
        if result.returncode != 0:
            stderr = result.stderr.decode(errors="replace") if isinstance(result.stderr, bytes) else result.stderr
            raise RuntimeError(f"Failed to set up the feathersdk conda environment: {stderr}")

    if _ZED_ROOT.exists():
        print_cli("Installing the ZED Python API into conda environment feathersdk ...")
        zed_api = _ZED_ROOT / "get_python_api.py"
        # The script downloads pyzed-*.whl into the working directory and opens it with 'wb'. A leftover
        # wheel in $HOME from a previous sudo run is owned by root, and the script reports that as "run as admin".
        wheel_dir = Path(tempfile.mkdtemp(prefix="zed-python-api-"))
        cmd = (
            f". {shlex.quote(str(conda_sh))} && conda activate feathersdk && "
            f"python3 {shlex.quote(str(zed_api))}"
        )
        try:
            result = FeatherShellProcess(cmd, shell=True, cwd=str(wheel_dir)).start().wait(timeout=600.0).get_result()
        finally:
            rmtree(wheel_dir, ignore_errors=True)
        if result.returncode != 0:
            stderr = result.stderr.decode(errors="replace") if isinstance(result.stderr, bytes) else result.stderr
            raise RuntimeError(f"Failed to install the ZED Python API: {stderr}")
        # A previous sudo run may have left pyzed-*.whl in the home directory. It is not needed after install.
        for wheel in get_home_dir().glob("pyzed-*.whl"):
            wheel.unlink()

    # The installer runs as whatever user we are; chown back when sudo'd as root.
    if currently_running_as_root():
        chown_tree(output_dir, get_login_user().pw_uid, get_login_user().pw_gid)


def _urdf_zip_url(version: str) -> str:
    """Public URL of the URDF zip uploaded for ``version``."""
    return f"{_URDF_BASE_URL}/urdfs/{version}.zip"


def _assert_safe_urdf_relative(relative: str) -> None:
    """Reject zip entry names that would write outside the destination directory."""
    path = PurePosixPath(relative.replace("\\", "/").rstrip("/"))
    if path.is_absolute() or ".." in path.parts:
        raise RuntimeError(f"Refusing to write URDF path {relative!r} outside the destination directory.")


def _download_urdf_zip(version: str, dest: Path) -> None:
    """Download the versioned URDF zip to ``dest``."""
    url = _urdf_zip_url(version)
    try:
        with urllib.request.urlopen(url, timeout=120) as response, open(dest, "wb") as handle:
            copyfileobj(response, handle)
    except urllib.error.HTTPError as exc:
        if exc.code == 404:
            raise FileNotFoundError(f"URDF for version {version} does not exist at {url}") from exc
        raise RuntimeError(f"Failed to download {url}: {exc}") from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(f"Failed to download {url}: {exc}") from exc


def _extract_urdf_zip(archive: Path, dest: Path) -> None:
    """Unpack ``archive`` into ``dest``, writing file bytes and ignoring symlink metadata."""
    try:
        zipped = zipfile.ZipFile(archive)
    except zipfile.BadZipFile as exc:
        raise RuntimeError(f"Downloaded URDF {archive.name} is not a valid zip file.") from exc
    with zipped:
        for info in zipped.infolist():
            name = info.filename.replace("\\", "/")
            if not name or name.endswith("/"):
                relative = name.rstrip("/")
                if relative:
                    _assert_safe_urdf_relative(relative)
                    (dest / relative).mkdir(parents=True, exist_ok=True)
                continue
            _assert_safe_urdf_relative(name)
            target = dest / name
            target.parent.mkdir(parents=True, exist_ok=True)
            with zipped.open(info) as source, open(target, "wb") as handle:
                copyfileobj(source, handle)


def _install_urdf(version: str) -> None:
    """Download ``version``'s URDF zip and unpack it into the feathersys URDF directory."""
    dest = get_urdf_dir()
    print_cli(f"Downloading URDF {version} from {_urdf_zip_url(version)} to {dest} ...")
    staging = Path(tempfile.mkdtemp(prefix=".feather-urdf-", dir=str(dest.parent)))
    try:
        archive = staging / f"{version}.zip"
        extracted = staging / "contents"
        extracted.mkdir()
        _download_urdf_zip(version, archive)
        _extract_urdf_zip(archive, extracted)
        if dest.exists():
            if dest.is_dir():
                rmtree(dest)
            else:
                dest.unlink()
        move(str(extracted), str(dest))
    except Exception:
        rmtree(staging, ignore_errors=True)
        raise
    chmod_tree(dest, 0o777)


_APT_HOLD_COMMAND = (
    "dpkg-query -W -f='${db:Status-Status} ${binary:Package}\\n' 'nvidia-l4t-*' "
    "| awk '$1 == \"installed\" { print $2 }' | xargs -r sudo apt-mark hold"
)
"""Hold every installed ``nvidia-l4t-*`` package. Records that are not installed, such as a package with no
candidate, are skipped. ``xargs -r`` does nothing when none match."""


def _install_apt_hold() -> None:
    """Hold installed ``nvidia-l4t-*`` packages so apt will not upgrade them."""
    print_cli("Holding nvidia-l4t packages ...")
    result = FeatherShellProcess(_APT_HOLD_COMMAND, shell=True).start().wait(timeout=120.0).get_result()
    if result.returncode != 0:
        detail = (result.stdout or b"").decode(errors="replace") + (result.stderr or b"").decode(errors="replace")
        raise RuntimeError(f"Failed to hold nvidia-l4t packages: {detail}")
    print_cli("nvidia-l4t packages held.")


def _install_teensy_build() -> None:
    """Install the Teensy firmware toolchain by running ``make install-cli``.

    Keep this process's controlling terminal. ``FeatherShellProcess`` starts a new
    session and pipes stdin, so a ``sudo`` inside ``make`` cannot prompt and cannot
    reuse the credential from ``sudo feathercli``. The Makefile runs arduino-cli as
    ``SUDO_USER`` and runs root steps directly when it is already root.
    """
    print_cli(f"Installing Teensy build tools with `make install-cli` in {_TEENSY_DIR} ...")
    command = ["make", "-C", str(_TEENSY_DIR), "install-cli"]
    try:
        result = subprocess.run(command, timeout=1800)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"`{' '.join(command)}` timed out after {exc.timeout:g} seconds") from exc
    if result.returncode != 0:
        raise RuntimeError(f"`{' '.join(command)}` exited {result.returncode}")

    chmod_tree(_TEENSY_DIR, 0o777)
    print_cli("Teensy build tools installed.")


def _zed_sdk_url(jetpack: str) -> str:
    """Installer URL for ``jetpack``. See ``_ZED_SDK_URLS`` for which versions share a key."""
    try:
        version = [int(part) for part in jetpack.split(".")]
    except ValueError:
        version = []

    # Highest key in the same major.minor that is <= this version. Missing parts count as 0.
    matched_url = None
    matched_parts: List[int] = []
    for key, url in _ZED_SDK_URLS.items():
        parts = [int(part) for part in key.split(".")]
        if version[:2] != parts[:2]:
            continue
        width = max(len(version), len(parts))
        key_n = parts + [0] * (width - len(parts))
        ver_n = version + [0] * (width - len(version))
        if key_n <= ver_n and parts > matched_parts:
            matched_url, matched_parts = url, parts

    if matched_url is None:
        supported = ", ".join(_ZED_SDK_URLS)
        raise RuntimeError(f"JetPack {jetpack} has no ZED SDK installer. Supported versions: {supported}.")
    if not matched_url:
        raise RuntimeError(f"No ZED SDK installer URL is set for JetPack {jetpack}.")
    return matched_url


def _install_zed() -> None:
    """Download this JetPack's ZED SDK installer and run ``[file] -- silent``.

    ``zstd`` is installed before the download. The installer is a ``.zstd.run`` archive and needs it to unpack.
    ``/usr/local/zed`` is made world-accessible afterwards, so a sudo install is usable by the login user.
    """
    l4t = _l4t_release()
    if l4t is None:
        raise RuntimeError("Could not read the JetPack version from /etc/nv_tegra_release.")
    jetpack = _L4T_TO_JETPACK.get(l4t)
    if jetpack is None:
        raise RuntimeError(f"L4T {l4t} does not map to a known JetPack version.")
    url = _zed_sdk_url(jetpack)

    print_cli("Installing system package `zstd` ...")
    ensure_system_package("zstd", allow_install=True)

    name = Path(urllib.parse.urlparse(url).path).name or "zed_sdk.run"
    dest = _ZED_SDK_DOWNLOAD_DIR / name
    print_cli(f"Downloading ZED SDK for JetPack {jetpack} from {url} to {dest} ...")
    try:
        with urllib.request.urlopen(url, timeout=600) as response, open(dest, "wb") as handle:
            copyfileobj(response, handle)
    except urllib.error.URLError as exc:
        raise RuntimeError(f"Failed to download {url}: {exc}") from exc
    os.chmod(dest, dest.stat().st_mode | 0o111)

    print_cli(f"Running `{dest} -- silent` ...")
    try:
        result = subprocess.run([str(dest), "--", "silent"], timeout=3600)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"`{dest} -- silent` timed out after {exc.timeout:g} seconds") from exc
    if result.returncode != 0:
        raise RuntimeError(f"`{dest} -- silent` exited {result.returncode}")
    # A sudo install leaves this tree owned by root. 0777 lets the login user use it.
    chmod_tree(_ZED_ROOT, 0o777)
    print_cli("ZED SDK installed.")


def _verify_installation() -> None:
    """Verifies that the system is installed correctly."""
    # Make sure required directories and files exist. These must exist, so raise an error if they don't.
    if not get_root_feather_path().exists():
        raise FileNotFoundError(f"Root feathersys directory {get_root_feather_path()} does not exist.")
    if not get_root_feather_path().is_dir():
        raise NotADirectoryError(f"Root feathersys path `{get_root_feather_path()}` is not a directory.")
    if not get_configs_dir().exists():
        raise FileNotFoundError(f"Configs directory {get_configs_dir()} does not exist.")
    if not get_configs_dir().is_dir():
        raise NotADirectoryError(f"Configs path `{get_configs_dir()}` is not a directory.")
    if not get_robot_config_path().exists():
        raise FileNotFoundError(f"Robot config file {get_robot_config_path()} does not exist.")
    if not get_robot_config_path().is_file():
        raise FileNotFoundError(f"Robot config path `{get_robot_config_path()}` is not a file.")
    if not get_urdf_dir().exists():
        raise FileNotFoundError(f"URDF directory {get_urdf_dir()} does not exist.")
    if not get_urdf_dir().is_dir():
        raise NotADirectoryError(f"URDF path `{get_urdf_dir()}` is not a directory.")
    for relative in _REQUIRED_URDF_FILES:
        path = get_urdf_dir() / relative
        if not path.is_file():
            raise FileNotFoundError(f"Required URDF file {path} does not exist.")
    
    # Check for other potential issues, which can just be warning messages.
    errors = []

    try:
        load_configs(get_robot_config_path())
    except Exception as e:
        errors.append(f"Failed to import robot config: {e}")
    
    for package in _SYSTEM_PACKAGES:
        try:
            ensure_system_package(package, allow_install=False)
        except Exception as e:
            errors.append(f"Could not find system package `{package}`: {e}")
    
    if errors:
        details = "\n\t* ".join(errors)
        raise RuntimeError(f"System is not installed correctly. Errors: {details}")


def install(
    version: Optional[str] = None,
    root_dir: Optional[Union[str, Path]] = None,
    verify: bool = False,
    force: bool = False,
    install_configs: bool = True,
    install_urdf: bool = False,
    install_conda: bool = False,
    install_system_packages: bool = False,
    install_apt_hold: bool = False,
    install_setup_ethernet: bool = False,
    install_teensy_build: bool = False,
    install_zed: bool = False,
) -> int:
    """Install Feather onto the system by copying versioned robot configs.

    Args:
        version: Config set to copy. Must be one of ``AVAILABLE_VERSIONS``.
            Not required when ``verify`` is True.
        root_dir: The root directory to install Feather into. Defaults to ``/feathersys``.
        verify: If True, do not install. Instead, verify that the system is installed correctly.
        force: If True, overwrite any existing files or directories. Otherwise, an error is raised if any exist.
        install_configs: Whether to install the configs. Defaults to True.
        install_urdf: Whether to download and unzip the URDF for ``version``. Defaults to False;
            pass ``--all`` or ``--install-urdf`` on the CLI.
        install_conda: Whether to install conda (if not already installed) and the ``feathersdk``
            environment. Defaults to False; pass ``--all`` or ``--install-conda`` on the CLI.
        install_system_packages: Whether to install system packages (EG: `make`, `libnss-mdns`, etc). Defaults to False;
            pass ``--all`` or ``--install-system-packages`` on the CLI.
        install_apt_hold: Whether to hold installed ``nvidia-l4t-*`` packages. Defaults to False;
            pass ``--all`` or ``--install-apt-hold`` on the CLI.
        install_setup_ethernet: Whether to configure the Teensy ethernet link. Defaults to False;
            pass ``--all`` or ``--install-setup-ethernet`` on the CLI. A DHCP server on the port leaves the
            Jetson as a client. No answer makes the Jetson the DHCP server for a directly connected Teensy.
        install_teensy_build: Whether to install the Teensy firmware build toolchain (``make install-cli``).
            Defaults to False; pass ``--all`` or ``--install-teensy-build`` on the CLI.
        install_zed: Whether to install the ZED SDK for this machine's JetPack version.
            Defaults to False; pass ``--all`` or ``--install-zed`` on the CLI. Installs ``zstd`` first.

    Returns:
        0 on success, 1 on failure.
    """
    if root_dir is not None:
        _set_in_configs(True)
        set_root_feather_path(Path(root_dir))
        _set_in_configs(False)
    
    root = get_root_feather_path(allow_nonexistent=True)

    if verify:
        try:
            _verify_installation()
        except Exception as e:
            print_cli(f"ERROR: System is not installed correctly: {e}")
            return 1
        print_cli("System seems to be installed correctly!")
        return 0

    if install_configs or install_urdf:
        if version is None:
            raise ValueError(
                f"Must specify --version when installing configs or the URDF. Available: {AVAILABLE_VERSIONS}"
            )
        if version not in AVAILABLE_VERSIONS:
            raise ValueError(f"Invalid version: {version}. Must be one of {AVAILABLE_VERSIONS}")
    
    print_cli(f"Installing Feather into `{root}`")

    root.mkdir(parents=True, exist_ok=True)
    os.chmod(root, 0o777, follow_symlinks=False)

    if not force:
        _check_for_overwrite(install_configs, install_urdf)

    # System packages go first: later steps need them (conda downloads with wget).
    if install_system_packages:
        for package in _SYSTEM_PACKAGES:
            print_cli(f"Installing system package `{package}` ...")
            ensure_system_package(package, allow_install=True)

    if install_zed:
        try:
            _install_zed()
        except Exception as e:
            print_cli(f"ERROR: Failed to install the ZED SDK: {e}")
            return 1

    if install_configs:
        _copy_configs(ensure(version))

    if install_urdf:
        _install_urdf(ensure(version))
    
    if install_conda:
        _install_conda()

    if install_apt_hold:
        try:
            _install_apt_hold()
        except Exception as e:
            print_cli(f"ERROR: Failed to hold nvidia-l4t packages: {e}")
            return 1

    if install_setup_ethernet:
        from feathersdk.cli.setup_ethernet import setup_ethernet
        try:
            setup_ethernet()
        except Exception as e:
            print_cli(f"ERROR: Failed to setup ethernet. You will have to set it up manually: {e}")
            return 1

    if install_teensy_build:
        try:
            _install_teensy_build()
        except Exception as e:
            print_cli(f"ERROR: Failed to install Teensy build tools: {e}")
            return 1

    return 0
