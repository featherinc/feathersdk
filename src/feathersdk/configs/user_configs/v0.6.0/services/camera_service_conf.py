from feathersdk.robot.services import ZedCameraServiceConfig, ZedCameraVersion, CameraResolution

zed_2i_camera_config = ZedCameraServiceConfig(
    version=ZedCameraVersion.ZED_2i,
    resolution=CameraResolution.HD720,
    fps=30,
)

zed_x_camera_config = ZedCameraServiceConfig(
    version=ZedCameraVersion.ZED_X,
    resolution=CameraResolution.HD1200,
    fps=30,
)
