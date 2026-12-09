# arm_bridge's view of the board, for the editor panel. Sent about 10 times a second.
bool connected
string state       # board state: IDLE, RUNNING, STOPPING, HOMING, FAULT; empty if not connected
bool homed
bool enabled
bool running       # a "Run on arm" is in progress
float64 progress   # seconds into the run, including the move to the path's start
float64 duration   # total seconds of the run
string message     # latest news for the user: errors, "Path finished", ...
bool jog_enabled   # live jogging (/arm/jog) is switched on (/arm/jog_enable)
bool jogging       # a jog is moving the arm now

# Per joint, in the board's order (Theta, Z, R, Yaw, Pitch, Focus). Empty if not connected.
string[] joint_names   # URDF names
float64[] positions    # rad, or m for Z and R
int32[] steps          # the board's raw step counts
float64[] lower        # soft limits from arm_bridge's config
float64[] upper
bool[] found           # the position came from homing (HOME), since it was last lost

string[] homeable      # URDF names of the joints that can home (/arm/home_joint); empty if
                       # not connected or the firmware can't
