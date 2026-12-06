# A GNSS fix: position, motion, orientation, their uncertainties, and the
# status and signals behind them. Supplements sensor_msgs/NavSatFix.
#
# Supersedes GPSFix. Units follow REP 103: SI, with angles in radians, except
# latitude and longitude, which are in degrees as in sensor_msgs/NavSatFix.
# NaN means unknown.
std_msgs/Header header

GNSSStatus status

# Latitude (degrees). Positive is north of the equator; negative is south.
float64 latitude

# Longitude (degrees). Positive is east of the prime meridian; negative west.
float64 longitude

# Altitude (meters) above the WGS 84 ellipsoid.
float64 altitude

# Direction of travel over the ground (radians), clockwise from true north,
# from 0 to 2 pi.
float64 course_over_ground

# Horizontal speed over the ground (meters/second).
float64 speed_over_ground

# Vertical speed (meters/second). Positive is up.
float64 vertical_speed

# Device orientation (radians), as REP 103 has it for an ENU frame: roll about
# the forward (x) axis, pitch about the left (y) axis, and yaw about the up (z)
# axis, counterclockwise from east.
float64 roll
float64 pitch
float64 yaw

# Time of the fix as the receiver reports it (seconds since the Unix epoch).
float64 time

## Dilution of precision (unitless)

# Total (positional-temporal) dilution of precision
float64 gdop

# Positional (3D) dilution of precision
float64 pdop

# Horizontal dilution of precision
float64 hdop

# Vertical dilution of precision
float64 vdop

# Temporal dilution of precision
float64 tdop

## Uncertainty of measurement, 95% confidence

# Spherical position uncertainty (meters)
float64 err_spherical

# Horizontal position uncertainty (meters)
float64 err_horizontal

# Vertical position uncertainty (meters)
float64 err_vertical

# Course over ground uncertainty (radians)
float64 err_course_over_ground

# Speed over ground uncertainty (meters/second)
float64 err_speed_over_ground

# Vertical speed uncertainty (meters/second)
float64 err_vertical_speed

# Time uncertainty (seconds)
float64 err_time

# Orientation uncertainty (radians)
float64 err_roll
float64 err_pitch
float64 err_yaw

# Position covariance (meters^2) defined relative to a tangential plane
# through the reported position. The components are East, North, and
# Up (ENU), in row-major order.
float64[9] position_covariance

uint8 COVARIANCE_TYPE_UNKNOWN = 0
uint8 COVARIANCE_TYPE_APPROXIMATED = 1
uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN = 2
uint8 COVARIANCE_TYPE_KNOWN = 3

uint8 position_covariance_type
