# Detailed receiver-reported quality for one GNSS epoch (u-blox F9P).
# header.stamp equals the NavSatFix stamp of the same epoch (GNSS UTC measurement time).
# All values are receiver reports or statistics of them, not measured truth.
# Unavailable floating values are NaN and the matching valid bit is clear.
std_msgs/Header header

uint32 PVT_VALID=1
uint32 VELOCITY_VALID=2
uint32 DOP_VALID=4
uint32 SATELLITES_VALID=8
uint32 CORRECTION_AGE_VALID=16
uint32 valid_fields

# --- NAV-PVT ---
uint8 fix_type            # UBX fixType: 0 none, 2 2D, 3 3D, 4 GNSS+DR, 5 time only
bool gnss_fix_ok
bool diff_soln
uint8 carrier_solution    # 0 none, 1 RTK float, 2 RTK fixed
uint8 satellites_used     # NAV-PVT numSV
float32 h_acc_m
float32 v_acc_m
float32 t_acc_s
float32 vel_north_mps
float32 vel_east_mps
float32 vel_down_mps
float32 ground_speed_mps
float32 speed_acc_mps
float32 heading_motion_deg
float32 heading_acc_deg
float32 correction_age_max_s   # upper bound of NAV-PVT lastCorrectionAge bucket

# --- NAV-DOP ---
float32 gdop
float32 pdop
float32 hdop
float32 vdop
float32 ndop
float32 edop

# --- NAV-SAT summary (used = receiver's svUsed flag) ---
uint8 satellites_tracked        # cno > 0
uint8 constellations_used       # distinct gnssId among used
uint8 used_cn0_ge_35            # used satellites with C/N0 >= 35 dB-Hz
float32 used_cn0_mean_top4      # dB-Hz
float32 used_cn0_median         # dB-Hz
float32 used_cn0_min            # dB-Hz
uint8 used_low_elevation        # used with elevation < 15 deg
uint8 used_high_elev_weak       # used, elevation >= 45 deg, C/N0 < 30 dB-Hz (multipath/obstruction hint)
float32 used_pr_residual_rms_m  # RMS pseudorange residual of used satellites

# --- NAV-SAT per satellite (same order in every array) ---
uint8[] sat_gnss_id
uint8[] sat_sv_id
uint8[] sat_cn0
int8[] sat_elevation_deg
int16[] sat_azimuth_deg
float32[] sat_pr_residual_m
bool[] sat_used
uint8[] sat_quality       # qualityInd 0..7

# --- timing ---
# Host ROS clock at receipt minus GNSS epoch time. Positive = arrived after the
# measurement (normal). Large values or negative values point to a host clock offset.
float64 receipt_minus_epoch_s
