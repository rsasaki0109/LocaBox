#!/usr/bin/env python3
"""Small geodesy helpers: geodetic <-> ECEF <-> local ENU, and UTM.

Ellipsoid parameters default to WGS84. GRS80 differs only in the flattening
(sub-millimeter for these uses). UTM uses the Krueger series to n^6, which is
accurate to well below a millimeter inside a zone.
"""

from __future__ import annotations

import math

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
GRS80_F = 1.0 / 298.257222101
UTM_K0 = 0.9996
UTM_E0 = 500000.0


def lla_to_ecef(lat: float, lon: float, h: float, a: float = WGS84_A, f: float = WGS84_F) -> tuple[float, float, float]:
    e2 = f * (2.0 - f)
    phi, lam = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1.0 - e2 * math.sin(phi) ** 2)
    return ((n + h) * math.cos(phi) * math.cos(lam),
            (n + h) * math.cos(phi) * math.sin(lam),
            (n * (1.0 - e2) + h) * math.sin(phi))


def ecef_to_lla(x: float, y: float, z: float, a: float = WGS84_A, f: float = WGS84_F) -> tuple[float, float, float]:
    e2 = f * (2.0 - f)
    lam = math.atan2(y, x)
    p = math.hypot(x, y)
    phi = math.atan2(z, p * (1.0 - e2))
    h = 0.0
    for _ in range(10):
        n = a / math.sqrt(1.0 - e2 * math.sin(phi) ** 2)
        h = p / math.cos(phi) - n
        nxt = math.atan2(z, p * (1.0 - e2 * n / (n + h)))
        if abs(nxt - phi) < 1e-14:
            phi = nxt
            break
        phi = nxt
    n = a / math.sqrt(1.0 - e2 * math.sin(phi) ** 2)
    h = p / math.cos(phi) - n
    return math.degrees(phi), math.degrees(lam), h


def _enu_basis(lat0: float, lon0: float):
    phi, lam = math.radians(lat0), math.radians(lon0)
    sp, cp, sl, cl = math.sin(phi), math.cos(phi), math.sin(lam), math.cos(lam)
    east = (-sl, cl, 0.0)
    north = (-sp * cl, -sp * sl, cp)
    up = (cp * cl, cp * sl, sp)
    return east, north, up


def lla_to_enu(lat: float, lon: float, h: float, origin: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = lla_to_ecef(lat, lon, h)
    x0, y0, z0 = lla_to_ecef(*origin)
    d = (x - x0, y - y0, z - z0)
    return tuple(sum(b[i] * d[i] for i in range(3)) for b in _enu_basis(origin[0], origin[1]))


def enu_to_lla(e: float, n: float, u: float, origin: tuple[float, float, float]) -> tuple[float, float, float]:
    x0, y0, z0 = lla_to_ecef(*origin)
    be, bn, bu = _enu_basis(origin[0], origin[1])
    x = x0 + e * be[0] + n * bn[0] + u * bu[0]
    y = y0 + e * be[1] + n * bn[1] + u * bu[1]
    z = z0 + e * be[2] + n * bn[2] + u * bu[2]
    return ecef_to_lla(x, y, z)


def _utm_series(a: float, f: float):
    n = f / (2.0 - f)
    big_a = a / (1.0 + n) * (1.0 + n ** 2 / 4.0 + n ** 4 / 64.0 + n ** 6 / 256.0)
    alpha = (
        n / 2 - 2 * n ** 2 / 3 + 5 * n ** 3 / 16 + 41 * n ** 4 / 180 - 127 * n ** 5 / 288 + 7891 * n ** 6 / 37800,
        13 * n ** 2 / 48 - 3 * n ** 3 / 5 + 557 * n ** 4 / 1440 + 281 * n ** 5 / 630 - 1983433 * n ** 6 / 1935360,
        61 * n ** 3 / 240 - 103 * n ** 4 / 140 + 15061 * n ** 5 / 26880 + 167603 * n ** 6 / 181440,
        49561 * n ** 4 / 161280 - 179 * n ** 5 / 168 + 6601661 * n ** 6 / 7257600,
        34729 * n ** 5 / 80640 - 3418889 * n ** 6 / 1995840,
        212378941 * n ** 6 / 319334400,
    )
    beta = (
        n / 2 - 2 * n ** 2 / 3 + 37 * n ** 3 / 96 - n ** 4 / 360 - 81 * n ** 5 / 512 + 96199 * n ** 6 / 604800,
        n ** 2 / 48 + n ** 3 / 15 - 437 * n ** 4 / 1440 + 46 * n ** 5 / 105 - 1118711 * n ** 6 / 3870720,
        17 * n ** 3 / 480 - 37 * n ** 4 / 840 - 209 * n ** 5 / 4480 + 5569 * n ** 6 / 90720,
        4397 * n ** 4 / 161280 - 11 * n ** 5 / 504 - 830251 * n ** 6 / 7257600,
        4583 * n ** 5 / 161280 - 108847 * n ** 6 / 3991680,
        20648693 * n ** 6 / 638668800,
    )
    e = math.sqrt(f * (2.0 - f))
    return big_a, alpha, beta, e


def utm_central_meridian(zone: int) -> float:
    return zone * 6.0 - 183.0


def lla_to_utm(lat: float, lon: float, zone: int, a: float = WGS84_A, f: float = GRS80_F) -> tuple[float, float]:
    """Northern-hemisphere UTM easting, northing in meters."""
    big_a, alpha, _, e = _utm_series(a, f)
    phi = math.radians(lat)
    lam = math.radians(lon - utm_central_meridian(zone))
    t = math.sinh(math.atanh(math.sin(phi)) - e * math.atanh(e * math.sin(phi)))
    xi_p = math.atan2(t, math.cos(lam))
    eta_p = math.atanh(math.sin(lam) / math.sqrt(1.0 + t * t))
    xi, eta = xi_p, eta_p
    for j, aj in enumerate(alpha, start=1):
        xi += aj * math.sin(2 * j * xi_p) * math.cosh(2 * j * eta_p)
        eta += aj * math.cos(2 * j * xi_p) * math.sinh(2 * j * eta_p)
    return UTM_E0 + UTM_K0 * big_a * eta, UTM_K0 * big_a * xi


def utm_to_lla(easting: float, northing: float, zone: int, a: float = WGS84_A, f: float = GRS80_F) -> tuple[float, float]:
    big_a, _, beta, e = _utm_series(a, f)
    xi = northing / (UTM_K0 * big_a)
    eta = (easting - UTM_E0) / (UTM_K0 * big_a)
    xi_p, eta_p = xi, eta
    for j, bj in enumerate(beta, start=1):
        xi_p -= bj * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
        eta_p -= bj * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
    tau_p = math.sin(xi_p) / math.sqrt(math.sinh(eta_p) ** 2 + math.cos(xi_p) ** 2)
    lam = math.atan2(math.sinh(eta_p), math.cos(xi_p))
    tau = tau_p
    for _ in range(10):
        sigma = math.sinh(e * math.atanh(e * tau / math.sqrt(1.0 + tau * tau)))
        tau_i = tau * math.sqrt(1.0 + sigma * sigma) - sigma * math.sqrt(1.0 + tau * tau)
        step = (tau_p - tau_i) / math.sqrt(1.0 + tau_i * tau_i) * (1.0 + (1.0 - e * e) * tau * tau) / (
            (1.0 - e * e) * math.sqrt(1.0 + tau * tau))
        tau += step
        if abs(step) < 1e-14:
            break
    return math.degrees(math.atan(tau)), math.degrees(lam) + utm_central_meridian(zone)
