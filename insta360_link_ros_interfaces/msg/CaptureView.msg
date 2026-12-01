# One view of a capture sequence. Angles are REP-103 joint radians:
# + pan turns the head left, + tilt looks down.
string label          # left, front or right
string cradle_id
float64 pan_rad       # NaN = the configured preset for the label
float64 tilt_rad
string tilt_source    # corridor, stop_override or lidar
