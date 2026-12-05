"""Decoupled ToolSet catalog & MachineTooling pocket library (M8)."""

from typing import Any

_TOOL_LIBRARY_EXPORTS = frozenset(
    {
        "DEFAULT_TOOLS",
        "MachineToolingConfig",
        "ToolDefinition",
        "ToolKind",
        "ToolLibraryStore",
        "build_tool_link_solid",
        "default_tooling_config_for_manifest",
        "resolve_target_tool_link_id",
        "tool_to_geometry_spec",
    }
)

__all__ = sorted(_TOOL_LIBRARY_EXPORTS)


def __getattr__(name: str) -> Any:
    if name in _TOOL_LIBRARY_EXPORTS:
        from machine_sim.tooling import tool_library

        return getattr(tool_library, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
