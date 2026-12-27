"""Local east-north-up coordinates from latitude, longitude and altitude."""

import numpy as np

SEMI_MAJOR_AXIS = 6378137.0             # m, WGS 84
ECCENTRICITY_SQUARED = 6.69437999014e-3


class LocalFrame:
    """Tangent plane at a reference point, valid for a few kilometres around it."""

    def __init__(self, latitude, longitude, altitude):
        self.reference = (latitude, longitude, altitude)
        sin_lat = np.sin(np.radians(latitude))
        w = np.sqrt(1.0 - ECCENTRICITY_SQUARED * sin_lat**2)
        meridian = SEMI_MAJOR_AXIS * (1.0 - ECCENTRICITY_SQUARED) / w**3
        normal = SEMI_MAJOR_AXIS / w
        self._north = np.radians(1.0) * (meridian + altitude)
        self._east = np.radians(1.0) * (normal + altitude) * np.cos(np.radians(latitude))

    def to_enu(self, latitude, longitude, altitude):
        lat0, lon0, alt0 = self.reference
        return np.array([(longitude - lon0) * self._east,
                         (latitude - lat0) * self._north, altitude - alt0])
