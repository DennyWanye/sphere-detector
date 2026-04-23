from __future__ import annotations

import math


def add(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(v: tuple[float, float, float], s: float) -> tuple[float, float, float]:
    return (v[0] * s, v[1] * s, v[2] * s)


def dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(v: tuple[float, float, float]) -> float:
    return math.sqrt(dot(v, v))


def normalize(v: tuple[float, float, float]) -> tuple[float, float, float]:
    length = norm(v)
    if length == 0:
        return (0.0, 0.0, 0.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def orthonormal_basis(
    axis: tuple[float, float, float], ref_direction: tuple[float, float, float]
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    w = normalize(axis)
    u = normalize(ref_direction)
    if norm(u) == 0:
        u = (1.0, 0.0, 0.0)
    # Re-orthogonalize ref direction against the sphere axis from the STEP placement.
    u = normalize(sub(u, scale(w, dot(u, w))))
    if norm(u) == 0:
        fallback = (1.0, 0.0, 0.0) if abs(w[0]) < 0.9 else (0.0, 1.0, 0.0)
        u = normalize(cross(fallback, w))
    v = normalize(cross(w, u))
    return u, v, w


def spherical_angles(
    point: tuple[float, float, float],
    center: tuple[float, float, float],
    basis: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
) -> tuple[float, float]:
    u, v, w = basis
    rel = normalize(sub(point, center))
    theta = math.atan2(dot(rel, v), dot(rel, u))
    phi = math.asin(clamp(dot(rel, w), -1.0, 1.0))
    return theta, phi


def point_from_angles(
    center: tuple[float, float, float],
    radius: float,
    basis: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    theta: float,
    phi: float,
) -> tuple[float, float, float]:
    u, v, w = basis
    cos_phi = math.cos(phi)
    direction = add(
        add(scale(u, cos_phi * math.cos(theta)), scale(v, cos_phi * math.sin(theta))),
        scale(w, math.sin(phi)),
    )
    return add(center, scale(direction, radius))

