"""Load a robot URDF into Pinocchio and extract drive-wheel geometry."""
import re
import json
import struct
import tempfile
from dataclasses import dataclass
import numpy as np
from feathersdk.logging import info, flush_logs
from feathersdk.utils.feathertypes import (
    Any, Dict, List, ModuleType, Optional, Path, PathLike, Protocol, Tuple, TYPE_CHECKING, cached_property, ensure, cast
)

if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


_PinocchioModel = Any
"""The ``pin.Model`` type. Can't be found by type checkers, so just use ``Any``."""


def get_pin_joint_id(model: _PinocchioModel, joint_name: str) -> int:
    """Returns the Pinocchio joint id for `joint_name`. Raises ValueError if the joint is not in the URDF."""
    jid: int = model.getJointId(joint_name)
    if jid >= model.njoints:  # Pinocchio returns njoints for unknown names instead of raising
        raise ValueError(f"Joint {joint_name!r} not found in URDF")
    return jid


@dataclass(frozen=True)
class WheelGeometry:
    """Geometric properties of a drive wheel extracted from URDF visual meshes."""
    name: str
    """URDF link / geometry name prefix for this wheel."""
    center: np.ndarray
    """Wheel mesh center in the URDF world/base frame at neutral configuration, meters."""
    radius: float
    """Wheel radius in meters (extent in the plane perpendicular to the axle)."""
    width: float
    """Wheel width in meters (extent along the axle / world Y at neutral)."""

    def to_json_dict(self) -> Dict[str, Any]:
        """Serialize this geometry to a JSON-compatible dictionary."""
        return {
            "name": self.name,
            "center": [float(x) for x in np.asarray(self.center).reshape(-1)],
            "radius": float(self.radius),
            "width": float(self.width),
        }

    @classmethod
    def from_json_dict(cls, data: Dict[str, Any]) -> "WheelGeometry":
        """Deserialize geometry from a JSON dictionary produced by ``to_json_dict``."""
        return cls(
            name=str(data["name"]),
            center=np.asarray(data["center"], dtype=np.float64),
            radius=float(data["radius"]),
            width=float(data["width"]),
        )


class URDFLoader:
    """Loads a robot URDF into a Pinocchio model and derives swerve-wheel geometry.

    Parameters
    ----------
    urdf_path: PathLike
        Path to the URDF file to load.
    robot: FeatherRobot
        The robot instance; used to read actuator ``urdf_link_name`` values for wheel extraction.
    """

    urdf_path: Optional[Path]
    """The path to the loaded URDF file."""

    def __init__(self, urdf_path: Optional[PathLike], robot: 'FeatherRobot'):
        self.robot = robot
        self.urdf_path = Path(urdf_path) if urdf_path is not None else None

        self._wheel_geom_path = (
            self.urdf_path.parent / "wheel_geometries.json" if self.urdf_path is not None else None
        )
        self._pkg_dirs = _resolve_package_dirs(self.urdf_path) if self.urdf_path is not None else []

        self._model = self._collision_model = self._visual_model = None
        self._wheel_geometries: Optional[Dict[str, WheelGeometry]] = None
    
    def _assert_nonnull_urdf_path(self) -> str:
        """Assert that the URDF path is not None."""
        if self.urdf_path is None:
            raise ValueError("URDF path was not set in the configs.")
        return str(self.urdf_path)

    @cached_property
    def pin_import(self) -> ModuleType:
        """The ``pinocchio`` module (imported lazily so it is not required unless used)."""
        import pinocchio
        return cast(ModuleType, pinocchio)

    @property
    def pin_all_models(self) -> Tuple[Any, Any, Any]:
        """Tuple of the pinocchio ``(model, collision_model, visual_model)``."""
        if self._model is not None and self._collision_model is not None and self._visual_model is not None:
            return self._model, self._collision_model, self._visual_model
        
        info(f"Building all pinocchio models from URDF...")
        flush_logs()  # Pinnochio will take over python execution before logs auto-flush

        self._model, self._collision_model, self._visual_model = self.pin_import.buildModelsFromUrdf(
            self._assert_nonnull_urdf_path(), package_dirs=self._pkg_dirs
        )
        return self._model, self._collision_model, self._visual_model

    @property
    def pin_model(self) -> Any:
        """The pinocchio kinematic model."""
        if self._model is None:
            self._model = self.pin_import.buildModelFromUrdf(self._assert_nonnull_urdf_path())
        return self._model

    @property
    def pin_collision_model(self) -> Any:
        """The pinocchio collision geometry model."""
        return self.pin_all_models[1]

    @property
    def pin_visual_model(self) -> Any:
        """The pinocchio visual geometry model."""
        return self.pin_all_models[2]

    @property
    def wheel_geometries(self) -> Dict[str, WheelGeometry]:
        """Drive-wheel geometries keyed by ``urdf_link_name``."""
        if self._wheel_geometries is None:
            self._wheel_geometries = self._load_wheel_geometries()
        return self._wheel_geometries

    def _load_wheel_geometries(self) -> Dict[str, WheelGeometry]:
        """Load wheel geometries from the JSON cache, or compute and save them."""
        self._assert_nonnull_urdf_path()
        wheel_path = ensure(self._wheel_geom_path)

        if wheel_path.exists():
            with open(wheel_path, "r") as f:
                info(f"Loading pre-computed wheel geometries from {wheel_path}")
                raw = json.load(f)
            return {key: WheelGeometry.from_json_dict(value) for key, value in raw.items()}

        wheel_geometries = self._calculate_wheel_geometries()
        payload = {key: geom.to_json_dict() for key, geom in wheel_geometries.items()}
        with open(wheel_path, "w") as f:
            json.dump(payload, f, indent=2)
            f.write("\n")
        return wheel_geometries

    def _calculate_wheel_geometries(self) -> Dict[str, WheelGeometry]:
        """Centers / radii from wheel meshes. Spin axis is world Y at neutral."""
        info(f"Calculating wheel geometries. This is one-time and takes ~45 seconds...")

        # Use pin_all_models so model and visual_model come from the same build.
        model, _, visual_model = self.pin_all_models
        data = model.createData()
        geom_data = self.pin_import.GeometryData(visual_model)
        q = self.pin_import.neutral(model)
        self.pin_import.forwardKinematics(model, data, q)
        self.pin_import.updateGeometryPlacements(model, data, visual_model, geom_data)

        wheel_links = {a.config.urdf_link_name for a in self.robot.actuators_by_id.values() if a.config.urdf_link_name}
        if not wheel_links:
            info("No actuator urdf_link_name values set; skipping wheel geometry extraction")
            return {}

        out: Dict[str, WheelGeometry] = {}
        for go in visual_model.geometryObjects:
            matched = next((w for w in wheel_links if go.name.startswith(w)), None)
            if matched is None or not go.meshPath:
                continue

            local = _load_stl_vertices(Path(go.meshPath)) * np.asarray(go.meshScale).reshape(3)
            oMg = geom_data.oMg[visual_model.getGeometryId(go.name)]
            R = np.asarray(oMg.rotation)
            t = np.asarray(oMg.translation).reshape(3)
            world = (R @ local.T).T + t

            center = 0.5 * (world.min(axis=0) + world.max(axis=0))
            rel = world - center
            # Radial distance in the plane perpendicular to the axle (Y).
            radius = float(np.max(np.hypot(rel[:, 0], rel[:, 2])))
            width = float(world[:, 1].max() - world[:, 1].min())
            out[matched] = WheelGeometry(matched, center, radius, width)

        missing = wheel_links - set(out)
        if missing:
            raise ValueError(
                f"URDF at {self.urdf_path} is missing visual meshes for urdf_link_name(s): {sorted(missing)}. "
                f"Found: {sorted(out)}"
            )
        info(f"Extracted wheel geometry for: {sorted(out)}")
        return out


def _package_xml_name(pkg_root: Path) -> Optional[str]:
    """The ``<name>`` in ``package.xml``, or None when that file has no name tag."""
    match = re.search(r"<name>\s*([^<]+?)\s*</name>", (pkg_root / "package.xml").read_text(errors="replace"))
    if match is None:
        return None
    name = match.group(1).strip()
    return name or None


def _pinocchio_package_search_dir(pkg_root: Path) -> Optional[str]:
    """A directory where ``package://<name>/...`` resolves to ``pkg_root``.

    Pinocchio joins each search directory with the path after ``package://``, and that path starts
    with the package name. The installed tree lives at ``/feathersys/urdf`` while ``package.xml`` and
    the mesh URIs name it ``URDF_C_Arm_03_description``, so the search directory needs a child with
    that name.
    """
    name = _package_xml_name(pkg_root)
    if name is None:
        return None
    if (pkg_root.parent / name).is_dir():
        return str(pkg_root.parent)

    alias_name = pkg_root.resolve().as_posix().lstrip("/").replace("/", "_")
    alias_root = Path(tempfile.gettempdir()) / "feathersdk-urdf-packages" / alias_name
    try:
        alias_root.mkdir(parents=True, exist_ok=True)
        link = alias_root / name
        target = pkg_root.resolve()
        if link.is_symlink():
            if link.resolve() != target:
                link.unlink()
                link.symlink_to(target, target_is_directory=True)
        elif not link.exists():
            link.symlink_to(target, target_is_directory=True)
    except OSError:
        return None
    return str(alias_root)


def _resolve_package_dirs(urdf_path: Path) -> List[str]:
    """Directories Pinocchio searches when a mesh path is not absolute.

    The installed package root (the directory with ``package.xml`` and ``meshes/``) is included, so
    paths like ``meshes/base_link.stl`` resolve there. Its parent is included for URDF files that
    still use ``package://<name>/...`` and have a sibling directory of that name. When the package
    directory name and the ``package.xml`` name differ, a search directory with a matching child
    name is added in front.
    """
    pkg_root = next(
        (current for current in (urdf_path.parent, urdf_path.parent.parent) if (current / "package.xml").is_file()),
        None,
    )
    if pkg_root is None:
        dirs = [str(urdf_path.parent.parent), str(urdf_path.parent.parent.parent)]
    else:
        dirs = [str(pkg_root), str(pkg_root.parent)]
        alias = _pinocchio_package_search_dir(pkg_root)
        if alias is not None and alias not in dirs:
            dirs.insert(0, alias)
    if str(urdf_path.parent) not in dirs:
        dirs.append(str(urdf_path.parent))
    return dirs


def _load_stl_vertices(path: Path) -> np.ndarray:
    """Load triangle vertices from a binary or ASCII STL file."""
    data = path.read_bytes()
    ntri = struct.unpack_from("<I", data, 80)[0]
    if 84 + ntri * 50 == len(data):
        verts = np.empty((ntri * 3, 3), dtype=np.float64)
        off = 84
        for i in range(ntri):
            vals = struct.unpack_from("<12fH", data, off)
            verts[3 * i] = vals[3:6]
            verts[3 * i + 1] = vals[6:9]
            verts[3 * i + 2] = vals[9:12]
            off += 50
        return verts

    text = data.decode("latin1", errors="ignore")
    parsed = [
        [float(x) for x in line.split()[1:4]]
        for line in text.splitlines()
        if line.strip().startswith("vertex")
    ]
    return np.asarray(parsed, dtype=np.float64)
