"""
roughness.py - Engebe bolgelerinden BeamNG yukseklik alani.

data/beamng_rl/scenario.json "roughness_zones" (MPPI cercevesi, metre):
    [x, y, radius, amplitude, wavelength]
      x, y       : bolge merkezi
      radius     : etki yaricapi (bu yaricapta engebe 0'a yumusar - kenarda duvar OLMAZ)
      amplitude  : tumsek yuksekligi [m]
      wavelength : tumsek dalga boyu [m]

terrain_height(x, y) -> BeamNG icin GERCEK yukseklik alani (beamng_bridge.py, import_heightmap).
MPPI'nin engebe katmani ayni bolgelerden rl_scenarios.py'de uretilir (kappa / kappa_ref);
_window ikisinde ortak.
"""
import math


def load_roughness_zones(raw_list):
    """roughness_zones (ham liste) -> [(x, y, R, amp, wl), ...]."""
    zones = []
    for z in raw_list:
        if len(z) >= 5:
            zones.append(tuple(float(v) for v in z[:5]))
    return zones


def _window(d, R):
    """Radyal raised-cosine pencere: merkezde 1 -> kenarda (d=R) 0.

    Bolge sinirinda yuksekligi yumusakca 0'a indirir; aksi halde ani yukseklik
    basamagi olusur ve bu FIZIKSEL BIR DUVAR gibi davranir (istemedigimiz sey).
    """
    if d >= R:
        return 0.0
    return 0.5 * (1.0 + math.cos(math.pi * d / R))


def terrain_height(x, y, zones):
    """MPPI (x, y) noktasindaki yukseklik [m] - tum bolgelerin pencereli toplamı.

    Not: ripple sin tabanli oldugu icin +/- (tepe ve cukur) uretir; bu normaldir.
    import_heightmap oncesi cagiran taraf min'i 0'a otelemeli (zMin).
    """
    z = 0.0
    for (cx, cy, R, amp, wl) in zones:
        d = math.hypot(x - cx, y - cy)
        if d < R:
            w = _window(d, R)
            ripple = 0.5 * (math.sin(2.0 * math.pi * x / wl) +
                            math.sin(2.0 * math.pi * y / wl))
            z += amp * w * ripple
    return z
