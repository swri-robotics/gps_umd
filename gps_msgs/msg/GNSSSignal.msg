# One signal received from one GNSS satellite.
#
# Multi-band receivers track several signals from each satellite (GPS L1 C/A
# and L2 CL, for one) and report each separately, so a satellite appears in a
# GNSSStatus once per signal, its PRN, constellation and position repeated.
#
# Angles are in radians, as REP 103 has it. NaN means unknown.

# Satellite identifier, unique across constellations in the NMEA-style
# numbering GPSd uses: GPS 1-32, SBAS 33-64 and 120-158, GLONASS 65-96,
# QZSS 193-202, BeiDou 201-263 and 401-463, Galileo 301-336.
int32 prn

# Constellation, as u-blox numbers them.
uint8 GNSS_ID_GPS=0
uint8 GNSS_ID_SBAS=1
uint8 GNSS_ID_GALILEO=2
uint8 GNSS_ID_BEIDOU=3
uint8 GNSS_ID_IMES=4
uint8 GNSS_ID_QZSS=5
uint8 GNSS_ID_GLONASS=6
uint8 GNSS_ID_NAVIC=7     # IRNSS
uint8 GNSS_ID_UNKNOWN=255 # The receiver did not say
uint8 gnss_id

# Signal within the constellation, as u-blox 9 and 10 number them; it only
# means something together with gnss_id:
#   GPS:     0 = L1 C/A, 3 = L2 CL, 4 = L2 CM, 6 = L5 I, 7 = L5 Q
#   SBAS:    0 = L1 C/A
#   Galileo: 0 = E1 C, 1 = E1 B, 3 = E5a I, 4 = E5a Q, 5 = E5b I, 6 = E5b Q,
#            8 = E6 B, 9 = E6 C, 10 = E6 A
#   BeiDou:  0 = B1I D1, 1 = B1I D2, 2 = B2I D1, 3 = B2I D2, 4 = B3I D1,
#            5 = B1C pilot, 6 = B1C data, 7 = B2a pilot, 8 = B2a data,
#            10 = B3I D2
#   QZSS:    0 = L1 C/A, 1 = L1 S, 4 = L2 CM, 5 = L2 CL, 8 = L5 I, 9 = L5 Q,
#            12 = L1 C/B
#   GLONASS: 0 = L1 OF, 2 = L2 OF
#   NavIC:   0 = L5 A
# A receiver that reports one signal per satellite reports 0, its primary
# signal.
uint8 SIGNAL_ID_UNKNOWN=255 # The receiver did not say
uint8 signal_id

# Elevation above the horizon (radians), from 0 to pi/2.
float64 elevation

# Azimuth (radians), clockwise from true north, from 0 to 2 pi.
float64 azimuth

# Carrier-to-noise density ratio, C/N0 (dB-Hz).
float64 cn0

# True if this signal is used in the navigation solution.
bool used
