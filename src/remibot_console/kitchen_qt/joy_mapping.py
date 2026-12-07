"""PS4-style joystick mapping verified against Peiyu's controller."""

BTN_CROSS = 0  # X - go to IDLE (home/init pose)
BTN_CIRCLE = 1  # Circle - toggle AUTO/MANUAL mode
BTN_TRIANGLE = 2  # Triangle - go to PREP_POSE
BTN_SQUARE = 3  # Square - OVER_POT, or exit the STIRRING loop
BTN_L1 = 4  # Stir clockwise in OVER_POT; start/stop recording while TEACHING
BTN_R1 = 5  # Stir counterclockwise, only in OVER_POT
BTN_L2 = 6  # L2 also reports as a button: pressed past its click point (gripper fallback)
BTN_R2 = 7  # R2 also reports as a button
BTN_SHARE = 8  # STOWED <-> TEACHING; in PREP_POSE (AUTO): replay the latest recording
BTN_OPTIONS = 9  # EMERGENCY STOP
BTN_PS = 10  # MANUAL: switch the jog between joints and the tool (Cartesian); the system may capture it
BTN_JOG_FRAME = BTN_PS
BTN_BACK_L = 11  # Back paddle L, same button as pressing the left stick (L3). MANUAL, six axes: joint5 - (joint jog)
BTN_BACK_R = 12  # Back paddle R, same button as pressing the right stick (R3). MANUAL, six axes: joint5 + (joint jog)

AXIS_DPAD_H = 6  # +1 LEFT, -1 RIGHT (checked 2026-12-07). Tool jog: left/right
AXIS_DPAD_V = 7  # +1 UP, -1 DOWN (checked 2026-12-07). Tool jog: up/down

AXIS_LEFT_LR = 0  # Manual mode only
AXIS_LEFT_UD = 1  # Manual mode only
AXIS_RIGHT_LR = 3  # Manual mode only
AXIS_RIGHT_UD = 4  # Manual mode only
AXIS_L2 = 2  # Manual mode only: trigger, rests at +1.0, pressed -1.0. Joint jog: J4 +; tool jog: open the gripper
AXIS_R2 = 5  # Manual mode only: trigger, rests at +1.0, pressed -1.0. Joint jog: J4 -; tool jog: close the gripper
