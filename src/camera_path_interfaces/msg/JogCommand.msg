# A live jog request for arm_bridge, on /arm/jog (from arm_teleop, or anything else).
# Each value is -1..1: a fraction of that axis's full jog speed (the jog caps in arm_bridge's
# config). arm_bridge treats a request older than its jog_timeout (0.15 s) as all zeros.
#
# Base frame = the URDF's base_link. x/y move the wrist (the Yaw axis) with the camera's
# heading held still (heading lock); z moves the camera up.
builtin_interfaces/Time stamp
float64 vx
float64 vy
float64 vz
float64 yaw_rate     # camera heading (pan): + = counterclockwise seen from above
float64 pitch_rate   # tilt: + = the Pitch joint's + direction
float64 focus_rate   # lens focus ring: + = toward close focus
