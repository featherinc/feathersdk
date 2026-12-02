from .tchl_motor import (
    TCHLMotor as TCHLMotor,
    TCHLMotorConfig as TCHLMotorConfig,
    TCHLFeedback as TCHLFeedback,
    TCHLDemand as TCHLDemand,
    TCHLStatus as TCHLStatus,
    tchl_rpm_to_speed as tchl_rpm_to_speed,
    tchl_speed_to_rpm as tchl_speed_to_rpm,
    tchl_fault_name as tchl_fault_name,
)
from feathersdk.quill_defs.python_qdefs.tchl_qdef import (
    TCHLParam as TCHLParam,
    TCHLParamCode as TCHLParamCode,
    TCHL_PARAMS as TCHL_PARAMS,
    TCHLVersion as TCHLVersion,
    TCHLControlMode as TCHLControlMode,
    TCHLState as TCHLState,
    TCHLStatusFlag as TCHLStatusFlag,
    TCHLFeedbackFrame as TCHLFeedbackFrame,
    TCHLFaultCode as TCHLFaultCode,
)
