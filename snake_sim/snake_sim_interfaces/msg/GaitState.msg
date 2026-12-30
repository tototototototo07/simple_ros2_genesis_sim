# Controller settings for the target curve, independent of tracking error.
string current_gait  # Last completed gait, initially Idle
string target_gait
float64 transition_progress  # 0 to 1, 1 when settled. Same gait during transition means inversion.
float64 radius  # m, used by Lateral and Helical
float64 s_h     # m, head position along the curve
float64 psi     # rad, twist angle
