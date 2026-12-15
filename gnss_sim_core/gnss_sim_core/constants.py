"""Physical and system constants (sources in the comments)."""

C = 299792458.0                     # speed of light [m/s]

# WGS-84 / GPS (IS-GPS-200)
GPS_MU = 3.986005e14                # [m^3/s^2]
GPS_OMEGA_E = 7.2921151467e-5       # Earth rotation rate [rad/s]
GPS_F_REL = -4.442807633e-10        # relativistic clock constant [s/m^0.5]

# Galileo (OS SIS ICD 2.1) and BeiDou (BDS-SIS-ICD-B1I 3.0)
GAL_MU = 3.986004418e14
GAL_OMEGA_E = 7.2921151467e-5
BDS_MU = 3.986004418e14
BDS_OMEGA_E = 7.2921150e-5

# GLONASS (ICD GLONASS 5.1, PZ-90)
GLO_MU = 3.9860044e14
GLO_AE = 6378136.0
GLO_J2 = 1.0826257e-3
GLO_OMEGA_E = 7.292115e-5

# carrier frequencies [Hz]
F_L1 = 1575.42e6                    # GPS L1, Galileo E1, QZSS L1, SBAS L1
F_B1I = 1561.098e6                  # BeiDou B1I
F_G1 = 1602.0e6                     # GLONASS G1 channel 0
DF_G1 = 0.5625e6                    # GLONASS G1 channel spacing

# code chip rates [chip/s]
CHIP_RATE_CA = 1.023e6
CHIP_RATE_GLO = 0.511e6
CHIP_RATE_B1I = 2.046e6

SYSTEMS = ('G', 'R', 'E', 'C', 'J')
SYSTEM_NAMES = {'G': 'GPS', 'R': 'GLONASS', 'E': 'Galileo', 'C': 'BeiDou', 'J': 'QZSS'}


def carrier_frequency(sys, glo_k=0):
    """L1-band carrier frequency of a system (GLONASS: FDMA channel glo_k)."""
    if sys == 'R':
        return F_G1 + glo_k * DF_G1
    if sys == 'C':
        return F_B1I
    return F_L1
