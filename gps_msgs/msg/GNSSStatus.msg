# The kind of fix a GNSS receiver has, what it comes from, and the satellite
# signals behind it.
#
# Supersedes GPSStatus, which has one entry per satellite and no way to say
# which signal an entry is.
std_msgs/Header header

# Measurement status. The same values as GPSStatus.
int16 STATUS_NO_FIX=-1    # Unable to fix position
int16 STATUS_FIX=0        # Normal fix
int16 STATUS_SBAS_FIX=1   # Fixed using a satellite-based augmentation system
int16 STATUS_GBAS_FIX=2   #          or a ground-based augmentation system
int16 STATUS_DGPS_FIX=18  # Fixed with DGPS
int16 STATUS_RTK_FIX=19   # Real-Time Kinematic, fixed integers
int16 STATUS_RTK_FLOAT=20 # Real-Time Kinematic, float integers
int16 STATUS_WAAS_FIX=33  # Fixed with WAAS
# Positions that are not a live GNSS fix. They read as a fix to code that
# checks status != STATUS_NO_FIX, which they are: each carries a position.
int16 STATUS_DR_FIX=34    # Dead reckoning only, with no GNSS in the solution
int16 STATUS_SIM_FIX=35   # Simulated
int16 STATUS_TIME_FIX=36  # Time-only receiver, reporting its surveyed or entered position
int16 status

# Sources of the position, motion and orientation: a bitmask of SOURCE_*.
uint16 SOURCE_NONE=0 # No information is available
uint16 SOURCE_GPS=1 # Using GNSS location [only valid for position_source]
uint16 SOURCE_POINTS=2 # Motion/orientation fix is derived from successive points
uint16 SOURCE_DOPPLER=4 # Motion is derived using the Doppler effect
uint16 SOURCE_ALTIMETER=8 # Using an altimeter
uint16 SOURCE_MAGNETIC=16 # Using magnetic sensors
uint16 SOURCE_GYRO=32 # Using gyroscopes
uint16 SOURCE_ACCEL=64 # Using accelerometers

uint16 motion_source # Source for speed, climb and course
uint16 orientation_source # Source for device orientation
uint16 position_source # Source for position

# Satellites used in the solution and visible. These count satellites, not
# signals: a satellite is used if any of its signals is.
uint16 satellites_used
uint16 satellites_visible

# Every signal the receiver reports, one entry per signal, so a satellite
# tracked on several signals appears once for each. (Not named "signals": Qt
# defines that as a macro, which would break this message in any Qt program.)
GNSSSignal[] satellite_signals
