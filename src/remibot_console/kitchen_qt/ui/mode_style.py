"""One colour per way the arm is being driven, used by the header pills and the 3D view.

    AUTO               blue    the state machine moves the arm (buttons start MoveIt moves)
    MANUAL, joint jog  amber   the sticks drive single joints
    MANUAL, tool jog   teal    the sticks drive the gripper in Cartesian space
    off pose           orange  jogged away from the pose the Layer 3 state names

Each entry: (label, text colour, background, border).
"""

from __future__ import annotations

OPERATION_STYLES = {
    "AUTO": ("AUTO", "#1e40af", "#dbeafe", "#93c5fd"),
    "JOINT": ("MANUAL · JOINT JOG", "#92400e", "#fef3c7", "#fbbf24"),
    "TOOL": ("MANUAL · TOOL JOG", "#115e59", "#ccfbf1", "#2dd4bf"),
}
OFF_POSE_STYLE = ("#9a3412", "#ffedd5", "#fb923c")


def operation_key(snapshot) -> str:
    """AUTO, JOINT or TOOL for a SystemStateSnapshot."""
    if getattr(snapshot, "mode", "AUTO") != "MANUAL":
        return "AUTO"
    return "TOOL" if getattr(snapshot, "manual_jog", "JOINT") == "TOOL" else "JOINT"


def pill_css(text: str, background: str, border: str) -> str:
    return (f"QLabel {{ background: {background}; border: 1px solid {border}; border-radius: 4px; "
            f"color: {text}; font-weight: 600; padding: 4px 8px; }}")
