import math
import re
import sys

def parse_dms(raw_str):
    matches = re.findall(r"(\d+)°(\d+)'([\d.,]+)\"([NSEW])", raw_str)
    if len(matches) != 2: return None
    def convert(m):
        d, mn, s, dr = m
        s_val = float(s.replace(',', '.'))
        res = float(d) + float(mn)/60 + s_val/3600
        if dr in ['S', 'W']: res = -res
        return res
    return convert(matches[0]), convert(matches[1])

def gk_projection(lat, lon):
    a = 6378137.0
    f = 1 / 298.25722
    b = a * (1 - f)
    e2 = (a**2 - b**2) / a**2
    ep2 = (a**2 - b**2) / b**2

    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)

    huso = int((lon + 180) / 6.0) + 1
    lon0_deg = huso * 6 - 183
    lon0_rad = math.radians(lon0_deg)

    N = a / math.sqrt(1 - e2 * math.sin(lat_rad)**2)
    T = math.tan(lat_rad)**2
    C = ep2 * math.cos(lat_rad)**2
    A = math.cos(lat_rad) * (lon_rad - lon0_rad)

    m1 = (1 - (e2 / 4) - (3 * e2**2 / 64) - (5 * e2**3 / 256)) * lat_rad
    m2 = (3 * e2 / 8 + 3 * e2**2 / 32 + 45 * e2**3 / 1024) * math.sin(2 * lat_rad)
    m3 = (15 * e2**2 / 256 + 45 * e2**3 / 1024) * math.sin(4 * lat_rad)
    m4 = (35 * e2**3 / 3072) * math.sin(6 * lat_rad)
    M = a * (m1 - m2 + m3 - m4)
    
    x_pos = 0.9996 * N * (A + (1 - T + C) * A**3 / 6 + (5 - 18 * T + T**2 + 72 * C - 58 * ep2) * A**5 / 120) + 500000
    y_pos = 0.9996 * (M + N * math.tan(lat_rad) * (A**2 / 2 + (5 - T + 9 * C + 4 * C**2) * A**4 / 24 + (61 - 58 * T + T**2 + 600 * C - 330 * ep2) * A**6 / 720))
    return x_pos, y_pos

if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(1)
    raw_input = " ".join(sys.argv[1:])
    coords = parse_dms(raw_input)
    if not coords:
        sys.exit(1)
    x, y = gk_projection(coords[0], coords[1])
    print(f"{x:.6f} {y:.6f}")
