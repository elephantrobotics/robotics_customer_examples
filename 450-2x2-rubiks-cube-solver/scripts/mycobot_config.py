"""
mycobot_config.py — myCobot Pro 450 + myGripper F100 configuration.
All POSES must be filled in after teaching on the real robot!
"""
import os

ROBOT_IP     = "192.168.0.232"
ROBOT_PORT   = 4500              # Pro 450 default port
MOVE_SPEED    = 50    # Default joint motion speed
TILT_SPEED    = 25    # Tilt motions are slightly slower
TURN_SPEED    = 25    # wrist rotation speed
GRIPPER_SPEED = 50    # F100 gripper speed

# HOME: safe rest pose
HOME_POSE = [-121.44, 0, 0, 0, 0, -43.5]

# pick_x: aligned vertically above the cube (gripper along the X axis)
PICK_X_POSE = [-123.2, -83.8, 7.2, -18.2, 6.7, 12.6]

# pick_y: same as pick_x but j6 rotated 90° (gripper along the Y axis)
PICK_Y_POSE = [-123, -75.4, -10.5, -10.5, 5.6, -75.4]

# tilt_x: flip motion on the X axis
TILT_X_POSE = [-89, -82.5, -91.5, 87.8, -77.9, 37]

TILT_Y_POSE_DEFAULT =   [1.8, 76.9, 82.9, -66.6, -87.7, -143]   # default
TILT_Y_POSE_AFTER_CW =  [1.8, 76.9, 82.9, -66.6, -87.7, 36.1]     # after turn_clockwise
TILT_Y_POSE_AFTER_CCW = [1.8, 76.9, 82.9, -66.6, -87.7, -143]   # after turn_counterclockwise
# Alias for backward compatibility with old code
TILT_Y_POSE = TILT_Y_POSE_DEFAULT

# Marker file path — turn scripts write ".last_turn=cw|ccw|180", tilt scripts read it
_LAST_TURN_DIR = os.path.dirname(os.path.abspath(__file__))
LAST_TURN_MARKER = os.path.join(_LAST_TURN_DIR, ".last_turn")


# myGripper F100 (force-controlled gripper) — pymycobot API
#
# Correct signatures:
#   set_pro_gripper_speed(speed, gripper_id=14)        # speed
#   set_pro_gripper_angle(angle, gripper_id=14)        # angle 0~100, 0=closed 100=open
#   set_pro_gripper_open(gripper_id=14)                # no arguments
#   set_pro_gripper_close(gripper_id=14)               # no arguments
#   set_pro_gripper_torque(torque, gripper_id=14)      # torque
#   set_pro_gripper_init(gripper_id=14)                # initialization

GRIPPER_ID           = 14     # F100 default CAN id
GRIPPER_OPEN_ANGLE   = 90     # Fully open (entering the grab position)
GRIPPER_HOLD_ANGLE   = 30     # Hold angle (kept during tilt/rotation)
GRIPPER_RELEASE_ANGLE = 60    # Release (when placing)
GRIPPER_TORQUE       = 50     # Force-controlled torque 0~100, the larger the tighter the grip


# Wait times (seconds)
WAIT_AFTER_MOVE    = 3.0    # after send_angles
WAIT_AFTER_TILT    = 4.0    # tilt is a slow motion
WAIT_AFTER_GRIPPER = 1.0    # after gripper action
WAIT_AFTER_TURN    = 3.0    # after wrist rotation

USE_POWER_ON       = True   # whether to power_on before send_angles
