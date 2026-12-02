from quill import UINT8, UINT16, UINT32, UINT64, QuillArray, QuillStruct


class CandumpTelemetry(QuillStruct):
    _PACKING = "packed"
    info = UINT8
    """Contains: [bus (3 bits), sent/recv (1 bit, 1 if sent), dlc (4 bits)]"""
    can_id = UINT32
    """The CAN ID of the message."""
    data = QuillArray("data", UINT8, 8)
    """The data of the message."""
    timestamp_ns = UINT64
    """Host-synced monotonic time from currtime_ns() at send/recv"""


class GetTelemetryPayloadHeader(QuillStruct):
    """Header for the get telemetry command payload."""
    num_telemetry_updates = UINT16
    """The number of telemetry updates."""


class GetTelemetrySingleTelemetryHeader(QuillStruct):
    """Header for a single telemetry update in the get telemetry command payload."""
    telemetry_id = UINT16
    """The ID of the telemetry update."""
    num_values = UINT16
    """The number of values in the telemetry update."""
