from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, TypeAlias, Literal, Final, Optional, Union, Set, Self, Dict, Iterable, 
)
from feathersdk.configs import PyDField, PyDBaseModel, TEST_DEFAULT, pyd_field_validator
from feathersdk.utils.time import timediff, currtime
from feathersdk.utils.math import EventThrottler, EventOverloadError

from .levels import LoggingLevel, INFO


DisableTagsType: TypeAlias = Literal[False]
"""Type alias for the `DISABLE_TAGS` object."""

DISABLE_TAGS: Final[DisableTagsType] = False
"""Used within the `debug_tags` field to disable filtering for certain frames."""


def _get_gl_state() -> '_GlobalLoggingState':
    """Get the global logging state. Only called in non-critical path."""
    from feathersdk.logging.init import _GL_STATE  # circular import
    return _GL_STATE()


class FrameLoggingConfig(PyDBaseModel):
    """Configuration for logging within a specific module."""
    file_level: Optional[LoggingLevel] = PyDField(
        default=None, json_schema_extra={TEST_DEFAULT: INFO, "root_default": INFO}
    )
    """The level to log to file at. Leave unset to use default value (either the parent's value on initialization, or 
       the old node's value if updating configs at runtime)"""
    console_level: Optional[LoggingLevel] = PyDField(
        default=None, json_schema_extra={TEST_DEFAULT: INFO, "root_default": INFO}
    )
    """The level to log to console at. Leave unset to use default value (either the parent's value on initialization, or 
       the old node's value if updating configs at runtime)"""
    debug_tags: Optional[Union[Set[str], DisableTagsType]] = PyDField(
        default=None, json_schema_extra={TEST_DEFAULT: DISABLE_TAGS, "root_default": DISABLE_TAGS}
    )
    """The tags to filter messages by. Set to `DISABLE_TAGS` (`False`) to disable filtering. Set to None to use default
       value (either the parent's value on initialization, or the old node's value if updating configs at runtime)"""

    @pyd_field_validator("debug_tags", mode="before")
    @classmethod
    def _validate_debug_tags(
        cls, value: Union[None, str, Iterable[str], DisableTagsType]
    ) -> Union[None, Set[str], DisableTagsType]:
        """Reject a plain string, and allow a boolean only when it is False. Other collections become a set of tags."""
        if value is None or value is False:
            return value
        if isinstance(value, str):
            raise ValueError("`debug_tags` cannot be a plain string. Pass a collection of tag names, or `False` to "
                             "disable filtering.")
        if isinstance(value, bool):
            raise ValueError("`debug_tags` boolean value must be `False` to disable filtering.")
        return set(value)

    max_rate: Optional[float] = PyDField(
        default=None, json_schema_extra={TEST_DEFAULT: -1.0, "root_default": -1.0}
    )
    """Max message rate (msgs/sec) before throttling. Set to < 0.0 to disable rate limiting. Leave unset to use default
       value (either the parent's value on initialization, or the old node's value if updating configs at runtime)"""
    leniency: Optional[float] = PyDField(
        default=None, json_schema_extra={TEST_DEFAULT: 5.0, "root_default": 5.0}
    )
    """The leniency to apply to the rate limiting. In short, will allow fast bursts of up to `max_rate / leniency` 
       messages before throttling would occur. See `EventThrottler` for more information. Leave unset to use default 
       value (either the parent's value on initialization, or the old node's value if updating configs at runtime)"""
    
    def shallow_copy_update_config(self, parent_config: "FrameLoggingConfig") -> Self:
        """Copy this config, updating None values from the parent config. Assumes parent config is already updated."""
        new_config = self.model_dump_dict()
        for key in [k for k, v in new_config.items() if v is None]:
            new_config[key] = getattr(parent_config, key)
        return type(self).model_validate(new_config)


class LoggingFrameNode:
    """A single node in the logging frame hierarchy."""
    frame_name: str
    """The name of this frame."""
    qual_name: str
    """The fully qualified name of this frame. IE: unique path to get to this frame from the root."""
    parent: Optional['LoggingFrameNode']
    """The parent node of this node, or None for the root node."""
    children: Dict[str, 'LoggingFrameNode']
    """The children nodes of this node, keyed by their name."""
    config: FrameLoggingConfig
    """The configuration for this frame."""
    throttler: Optional[EventThrottler]
    """The event throttler for this frame. If None, no rate limiting is applied at this node."""

    def __init__(self, name: str, parent: Optional["LoggingFrameNode"], config: FrameLoggingConfig):
        self.frame_name = name
        self.qual_name = "" if parent is None else name if parent.parent is None else f"{parent.qual_name}.{name}"
        self.parent = parent
        held = config.shallow_copy_update_config(parent.config) if parent is not None else config
        self.config = held.frozen_copy()
        self.children = {}

        assert self.config.max_rate is not None and self.config.leniency is not None, f"Config: {self.config}"

        self.throttler = None
        if self.config.max_rate >= 0.0:
            self.throttler = EventThrottler(max_rate=self.config.max_rate, leniency=self.config.leniency)
        
        if self.qual_name in _get_gl_state().frame_nodes:  # Shouldn't happen, but just in case
            raise ValueError(f"Frame node with qual_name \"{self.qual_name}\" already exists.")
        _get_gl_state().frame_nodes[self.qual_name] = self
    
    def get_filtered_loggers(
        self, level: LoggingLevel, tags: Optional[Iterable[str]], _loggers: Dict[str, "FeatherLogger"]
    ) -> Dict[str, "FeatherLogger"]:
        """Returns a list of loggers that are allowed to log the given message."""
        assert self.config.console_level is not None and self.config.file_level is not None, f"Config: {self.config}"

        # Check if we pass the filters for the console and file loggers and debug tags
        if self.config.console_level > level and "console" in _loggers:
            del _loggers["console"]
        if self.config.file_level > level and "file" in _loggers:
            del _loggers["file"]
        if isinstance(self.config.debug_tags, set):
            if tags is None or not any(tag in self.config.debug_tags for tag in tags):
                _loggers.clear()
        
        if len(_loggers) == 0:  # Early check for empty before calculating event throttling
            return _loggers
        
        # Make sure we aren't sending messages too fast and need to throttle
        if self.throttler is not None:
            try:
                self.throttler.new_event()
            except EventOverloadError:
                # Only log a warning if we haven't already logged one in the last cooldown period
                if timediff(_get_gl_state().last_overload_log_time) >= _get_gl_state().config.overload_log_cooldown:
                    msg = f"THROTTLED: Logging rate too high `{self.qual_name}` - Message(s) dropped."
                    _get_gl_state()._intralog(msg)
                    _get_gl_state().last_overload_log_time = currtime()
                
                return {}
        
        # Propagate the filtering up to all parent nodes
        return _loggers if self.parent is None else self.parent.get_filtered_loggers(level, tags, _loggers)
    
    def find_or_create_node(self, remaining_name: str) -> "LoggingFrameNode":
        """Find the node for the given remaining name. Creates new nodes as needed. Remanining_name must be non-empty
           and does not contain this node as a prefix. It is only children to find/create from this node."""
        child_frame_name, *remaining_name_parts = remaining_name.split(".")
        
        if child_frame_name not in self.children:
            self.children[child_frame_name] = LoggingFrameNode(child_frame_name, self, self.config)
        
        if len(remaining_name_parts) == 0:
            return self.children[child_frame_name]
        return self.children[child_frame_name].find_or_create_node(".".join(remaining_name_parts))
    
    def update_config(self, config: FrameLoggingConfig, propagate: bool = True, _first: bool = True) -> None:
        """Update the configuration for this node. Will propagate the update downwards to child nodes if needed.
           Throttler configurations are not propagated. Will not reset throttler values if it already exists."""
        self.config = config.shallow_copy_update_config(self.config).frozen_copy()
        assert self.config.leniency is not None, f"Config: {self.config}"

        # Set the throttler configs, only on the first node's update in case we propagate down to child nodes
        if _first:
            if self.config.max_rate is not None and self.config.max_rate >= 0.0:
                if self.throttler is None:
                    self.throttler = EventThrottler(max_rate=self.config.max_rate, leniency=self.config.leniency)
                else:
                    self.throttler.max_rate = self.config.max_rate
                    self.throttler.leniency = self.config.leniency
            else:
                self.throttler = None
        
        if propagate:
            for child in self.children.values():
                child.update_config(self.config, propagate, _first=False)
    
    def __str__(self) -> str:
        return f"LoggingFrameNode[\"{self.qual_name}\"]"
    def __repr__(self) -> str:
        return self.__str__()


if TYPE_CHECKING:
    from .init import _GlobalLoggingState
    from .loggers import FeatherLogger