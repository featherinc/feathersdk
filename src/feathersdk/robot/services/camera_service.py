from feathersdk.configs import PyDField, pyd_model_validator
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from feathersdk.utils.feathertypes import TYPE_CHECKING, Dict, Tuple, UniqueEnum, Any
import numpy as np


if TYPE_CHECKING:
    import cv2
    import pyzed.sl as sl
    from feathersdk.robot.robot import FeatherRobot
else:  # Don't import cv2 and sl until we need them
    cv2 = None
    sl = None


class CameraResolution(UniqueEnum):
    """Resolution of one ZED eye.

    ZED 2i: HD720 (1280×720), HD1080 (1920×1080), HD2K (2208×1242).
    ZED X: HD1200 (1920×1200), SVGA (960×600).
    """
    HD720 = 0
    HD1080 = 1
    HD2K = 2
    HD1200 = 3
    SVGA = 4


class CameraColorSpace(UniqueEnum):
    """The color space of the camera image output."""
    BGR = 0
    RGB = 1


class ZedCameraVersion(UniqueEnum):
    """The version of the camera."""
    ZED_2i = 0
    ZED_X = 1


# One-eye size in pixels. A resolution absent from a camera's map cannot be opened.
_CAMERA_RESOLUTIONS: Dict[ZedCameraVersion, Dict[CameraResolution, Tuple[int, int]]] = {
    ZedCameraVersion.ZED_2i: {
        CameraResolution.HD720: (1280, 720),
        CameraResolution.HD1080: (1920, 1080),
        CameraResolution.HD2K: (2208, 1242),
    },
    ZedCameraVersion.ZED_X: {
        CameraResolution.HD1200: (1920, 1200),
        CameraResolution.SVGA: (960, 600),
    },
}


class BinocularCameraView(UniqueEnum):
    """The view of the binocular camera to use."""
    LEFT = 0
    RIGHT = 1
    BOTH = 2


class ZedCameraServiceConfig(RobotModuleConfig):
    """Configuration for the camera service."""
    module_name: str = PyDField(default="camera_service")
    """The name of the module."""

    version: ZedCameraVersion = PyDField(default=ZedCameraVersion.ZED_2i)
    """The version of the camera."""
    resolution: CameraResolution = PyDField(default=CameraResolution.HD720)
    """The resolution of the camera. Must be a mode of `version`."""
    fps: int = PyDField(default=30)
    """The frame rate of the camera."""
    view: BinocularCameraView = PyDField(default=BinocularCameraView.BOTH)
    """Whether to use just the left/right, or both cameras. The `CameraService`'s `image` will be the selected view."""
    color_space: CameraColorSpace = PyDField(default=CameraColorSpace.BGR)
    """The color space of the camera image output."""
    brightness: int = PyDField(default=5)
    """The brightness of the camera."""
    whitebalance_temp: int = PyDField(default=5600)
    """The white balance temperature of the camera."""

    @pyd_model_validator(mode="after")
    def validate_resolution_for_version(self) -> "ZedCameraServiceConfig":
        modes = _CAMERA_RESOLUTIONS[self.version]
        if self.resolution not in modes:
            allowed = ", ".join(item.name for item in modes)
            raise ValueError(
                f"{self.version.name} does not support {self.resolution.name}. Supported resolutions: {allowed}."
            )
        return self


def _attempt_zed_imports() -> None:
    """Attempt to import the packages needed for the zed camera service, giving an informative error message on fail"""
    global sl, cv2
    failed_zed, failed_cv2 = False, False
    try:
        import pyzed.sl as sl
    except ImportError:
        failed_zed = True
    
    try:
        import cv2
    except ImportError:
        failed_cv2 = True
    
    if any([failed_zed, failed_cv2]):
        err_msg = "Failed to import packages for the zed camera service. Please install:"
        if failed_zed:
            err_msg += "\n\t- `pyzed.sl`: Look at ZED website for installation instructions."
        if failed_cv2:
            err_msg += "\n\t- `cv2`: `pip install opencv-python`"
        raise RuntimeError(err_msg)


_PyZEDCamera = Any
"""Type hint for the ZED camera object. Currently None since type checker can't infer the type from the import."""


class ZedCameraService(RobotModule[ZedCameraServiceConfig]):
    """A service that monitors the camera."""

    width: int
    """The width in pixels of a single camera."""
    height: int
    """The height in pixels of the camera."""
    total_width: int
    """The total width in pixels of the camera. This is `width * 2` if `config.view == BinocularCameraView.BOTH`, 
       otherwise `width`."""
    camera: _PyZEDCamera
    """The ZED camera object."""
    init_params: 'sl.InitParameters'
    """The initialization parameters for the zed camera."""
    runtime_params: 'sl.RuntimeParameters'
    """The runtime parameters for the zed camera."""

    image: np.ndarray
    """The image from the camera. If `config.view == BinocularCameraView.BOTH`, then this contains both left and right 
       images in a side-by-side format. Will be in `config.color_space` format.
       Shape: (height, total_width, 3), dtype: np.uint8."""

    def __init__(self, config: ZedCameraServiceConfig, robot: 'FeatherRobot') -> None:
        super().__init__(config, robot)
        _attempt_zed_imports()
        
        self.width, self.height = _CAMERA_RESOLUTIONS[self.config.version][self.config.resolution]
        self.sl_resolution = getattr(sl.RESOLUTION, self.config.resolution.name)
        model_name = {ZedCameraVersion.ZED_2i: "ZED2i", ZedCameraVersion.ZED_X: "ZED_X"}[self.config.version]
        devices = list(sl.Camera.get_device_list())
        if devices and all(device.camera_model.name != model_name for device in devices):
            found = ", ".join(f"{device.camera_model.name} (serial {device.serial_number})" for device in devices)
            raise RuntimeError(f"Config requests {self.config.version.name}, but the connected camera is {found}.")

        self._sl_view = {
            BinocularCameraView.LEFT: sl.VIEW.LEFT,
            BinocularCameraView.RIGHT: sl.VIEW.RIGHT,
            BinocularCameraView.BOTH: sl.VIEW.SIDE_BY_SIDE,
        }[self.config.view]

        self.total_width = self.width * 2 if self.config.view == BinocularCameraView.BOTH else self.width
        self.image = np.empty((self.height, self.total_width, 3), dtype=np.uint8)
        self.camera = sl.Camera()

        # Create the inialization parameters and open the zed camera
        self.init_params = sl.InitParameters()
        self.init_params.camera_resolution = self.sl_resolution
        self.init_params.camera_fps = self.config.fps
        self.init_params.depth_mode = sl.DEPTH_MODE.NONE
        self.reset_camera()

        # Randomly sample 10 pixels from the left image to detect a broken pipeline
        rng = np.random.default_rng(123456)
        self._bp_random_pxls = (rng.integers(0, self.total_width, size=10), rng.integers(0, self.height, size=10))
        self._bp_max_diff = 1
    
    def _fetch_imu(self) -> Any:
        """Read the latest IMU sample from the ZED SDK."""
        result = self.camera.get_sensors_data(self._sensors_data, sl.TIME_REFERENCE.CURRENT)
        if result != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Failed to get ZED IMU data: {result}")

        imu = self._sensors_data.get_imu_data()
        if not imu.is_available:
            raise RuntimeError("ZED IMU data is not available")
        return imu

    def get_imu_data(self) -> Tuple[float, float, float]:
        """Get the latest linear acceleration from the ZED camera.

        Values are in m/s^2 and include gravity. IMU frame: +X right of the camera,
        +Y down, +Z forward along the optical axis.
        """
        ax, ay, az = self._fetch_imu().get_linear_acceleration()
        return (float(ax), float(ay), float(az))

    def get_imu_angular_velocity(self) -> Tuple[float, float, float]:
        """Get the latest angular velocity from the ZED camera.

        Values are in rad/s. IMU frame: +X right of the camera, +Y down, +Z forward.
        """
        wx, wy, wz = self._fetch_imu().get_angular_velocity()
        return (float(np.deg2rad(wx)), float(np.deg2rad(wy)), float(np.deg2rad(wz)))
    
    def capture_image(self) -> None:
        """Capture an image from the camera, storing result in `self.image`."""
        result = self.camera.grab(self.runtime_params)
        if result != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Failed to grab ZED camera: {result}")
        
        self.camera.retrieve_image(self._sl_img, self._sl_view)
        color_space = cv2.COLOR_BGRA2BGR if self.config.color_space == CameraColorSpace.BGR else cv2.COLOR_BGRA2RGB
        cv2.cvtColor(self._sl_img.numpy(), color_space, self.image)
    
    def reset_camera(self) -> None:
        """Close and re-open the camera. Takes 5-10 seconds."""
        if self.camera.is_opened():
            self.camera.close()

        result = self.camera.open(self.init_params)
        if result != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"Failed to open ZED camera: {result}")
        
        self.camera.set_camera_settings(sl.VIDEO_SETTINGS.BRIGHTNESS, self.config.brightness)
        self.camera.set_camera_settings(sl.VIDEO_SETTINGS.WHITEBALANCE_TEMPERATURE, self.config.whitebalance_temp)
        self._sl_img = sl.Mat()
        self._sensors_data = sl.SensorsData()
        self.runtime_params = sl.RuntimeParameters()
    
    def detect_broken_pipeline(self, apply_fix: bool = True) -> bool:
        """Detect (and possibly fix) if the camera pipeline is broken.

        Sometimes, the camera pipeline will become broken due to a variety of reasons. For example, if the usb cable
        shakes and becomes loose for a second. When this happens, the resultant image will be homogenously colored.

        This function will sample random pixels from the image. If the pixels are all the same, we assume that the
        pipeline is broken. If `apply_fix` is True, the function will attempt to fix the pipeline by closing and
        re-opening the camera (this will take 5-10 seconds), then capture a fresh image.
        
        Args:
            apply_fix: Whether to apply the fix to the camera pipeline.
        
        Returns:
            False if the camera pipeline is not broken, True otherwise. If `apply_fix` is True and the pipeline is
            broken, the function will return True and the pipeline will be reset.
        """
        pixels = self.image[self._bp_random_pxls[1], self._bp_random_pxls[0], :]
        if np.all(np.abs(pixels - pixels[0]) < self._bp_max_diff):
            if apply_fix:
                self.reset_camera()
                self.capture_image()
            return True
        
        return False

    def _abort_impl(self) -> None:
        """Abort the camera service."""
        if self.camera is not None:
            self.camera.close()
            self.camera = None
