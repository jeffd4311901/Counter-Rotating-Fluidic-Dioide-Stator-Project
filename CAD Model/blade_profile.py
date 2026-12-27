# Shape designed in vector editor and CAD. Gemini Neon was model used to render the shape.

import math
from typing import Dict, List, Optional, Tuple

Point = Tuple[float, float]

# ViewBox: 0 0 10 7.5 (y-down SVG-style coordinates; height extends by CASCADE_PITCH for cascade)
# Exact 57.00 deg leading edge at A, exact 9.00 deg trailing edge at C and B.
# Compact chord = 5.8258, diffusing passage ratio W_out / W_in = 1.0800 at pitch = 2.4000.
SHAPE_CODE: Dict[str, Point] = {
    "A": (2.7500, 5.5000),   # 57 deg leading-edge node
    "B": (7.2500, 1.8000),   # 9 deg upper trailing-edge tip
    "C": (6.2500, 2.8536),   # 9 deg lower throat / notch node
    "P1": (4.9124, 2.1702),  # Upper quad Bezier control (57 deg -> 9 deg)
    "Q1": (4.2644, 3.1681),  # Lower quad Bezier control (57 deg -> 9 deg)
    "R1": (6.3400, 2.3500),  # Concave notch cubic control 1 (near C)
    "R2": (6.7500, 1.9900),  # Concave notch cubic control 2 (near B) 
}

# Vertical cascade spacing between adjacent blades yielding W_out / W_in = 1.0800
CASCADE_PITCH: float = 2.4000

SVG_PATH = (
    "M 2.7500 5.5000 "
    "Q 4.9124 2.1702 7.2500 1.8000 "
    "C 6.7500 1.9900 6.3400 2.3500 6.2500 2.8536 "
    "Q 4.2644 3.1681 2.7500 5.5000 Z"
)


def _lerp(p0: Point, p1: Point, t: float) -> Point:
    """Linearly interpolate between two 2D points at parameter t in [0, 1]."""
    return (p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t)


def quad_bezier(p0: Point, p1: Point, p2: Point, t: float) -> Point:
    """Evaluate a quadratic Bezier curve using de Casteljau's algorithm."""
    if t == 0.0:
        return p0
    if t == 1.0:
        return p2
    a = _lerp(p0, p1, t)
    b = _lerp(p1, p2, t)
    return _lerp(a, b, t)


def cubic_bezier(p0: Point, p1: Point, p2: Point, p3: Point, t: float) -> Point:
    """Evaluate a cubic Bezier curve using de Casteljau's algorithm."""
    if t == 0.0:
        return p0
    if t == 1.0:
        return p3
    a = _lerp(p0, p1, t)
    b = _lerp(p1, p2, t)
    c = _lerp(p2, p3, t)
    d = _lerp(a, b, t)
    e = _lerp(b, c, t)
    return _lerp(d, e, t)


def generate_shape_points(
    spec: Dict[str, Point] = SHAPE_CODE, samples: int = 200
) -> Dict[str, List[Point]]:
    """Generate sampled (x, y) coordinates for each boundary and the closed loop."""
    if samples < 2:
        raise ValueError("samples must be at least 2.")

    A, B, C = spec["A"], spec["B"], spec["C"]
    P1, Q1, R1, R2 = spec["P1"], spec["Q1"], spec["R1"], spec["R2"]

    upper = [quad_bezier(A, P1, B, i / samples) for i in range(samples + 1)]
    notch = [cubic_bezier(C, R1, R2, B, i / samples) for i in range(samples + 1)]
    lower = [quad_bezier(A, Q1, C, i / samples) for i in range(samples + 1)]

    # Closed contour: A -> B (upper) -> C (reversed notch) -> A (reversed lower)
    closed = upper[:-1] + list(reversed(notch))[:-1] + list(reversed(lower))

    return {"upper": upper, "lower": lower, "notch": notch, "closed": closed}


def _tangent_angle_deg(p0: Point, p1: Point) -> float:
    """Compute angle in degrees above horizontal in y-down SVG coordinates."""
    return math.degrees(math.atan2(p0[1] - p1[1], p1[0] - p0[0]))


def _min_distance(pt: Point, curve: List[Point]) -> float:
    """Return minimum Euclidean distance from a point to a sampled curve."""
    return min(math.hypot(x - pt[0], y - pt[1]) for x, y in curve)


def analyze_cascade(
    spec: Dict[str, Point] = SHAPE_CODE,
    pitch: float = CASCADE_PITCH,
    samples: int = 1000,
) -> Dict[str, float]:
    """Verify edge angles, chord length, solidity, and diffusing passage ratio."""
    shape = generate_shape_points(spec=spec, samples=samples)
    adjacent_upper = [(x, y + pitch) for x, y in shape["upper"]]

    w_in = _min_distance(spec["A"], adjacent_upper)
    w_out = _min_distance(spec["C"], adjacent_upper)
    chord = math.hypot(spec["B"][0] - spec["A"][0], spec["B"][1] - spec["A"][1])

    return {
        "leading_upper_deg": _tangent_angle_deg(spec["A"], spec["P1"]),
        "leading_lower_deg": _tangent_angle_deg(spec["A"], spec["Q1"]),
        "trailing_upper_deg": _tangent_angle_deg(spec["P1"], spec["B"]),
        "trailing_lower_deg": _tangent_angle_deg(spec["Q1"], spec["C"]),
        "chord_length": chord,
        "solidity": chord / pitch,
        "entry_width": w_in,
        "exit_width": w_out,
        "passage_ratio": w_out / w_in,
    }


def to_svg(
    closed: List[Point],
    filename: str = "blade.svg",
    cascade_pitch: Optional[float] = None,
) -> str:
    """Write a standalone SVG file (single blade, or two-blade cascade if pitch is set)."""
    height = 7.5 if cascade_pitch is None else 7.5 + cascade_pitch
    pts_primary = " ".join(f"{x:.4f},{y:.4f}" for x, y in closed)

    polygons = [
        f'  <polygon points="{pts_primary}" fill="rgba(255,59,31,0.18)" '
        'stroke="#ff3b1f" stroke-width="0.09" stroke-linejoin="round"/>'
    ]
    if cascade_pitch is not None:
        pts_second = " ".join(
            f"{x:.4f},{y + cascade_pitch:.4f}" for x, y in closed
        )
        polygons.append(
            f'  <polygon points="{pts_second}" fill="rgba(255,59,31,0.18)" '
            'stroke="#ff3b1f" stroke-width="0.09" stroke-linejoin="round"/>'
        )

    svg = (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 {height:.2f}">\n'
        f'  <rect width="10" height="{height:.2f}" fill="#18191c"/>\n'
        + "\n".join(polygons)
        + "\n</svg>\n"
    )
    with open(filename, "w", encoding="utf-8") as f:
        f.write(svg)
    return filename


if __name__ == "__main__":
    shape = generate_shape_points(samples=200)
    out = to_svg(shape["closed"], filename="blade.svg")
    cascade_out = to_svg(
        shape["closed"], filename="blade_cascade.svg", cascade_pitch=CASCADE_PITCH
    )
    metrics = analyze_cascade()
    print(f"Wrote {len(shape['closed'])} points to {out} and {cascade_out}")
    print(
        f"Leading edge:  {metrics['leading_upper_deg']:.2f} deg (upper), "
        f"{metrics['leading_lower_deg']:.2f} deg (lower)"
    )
    print(
        f"Trailing edge: {metrics['trailing_upper_deg']:.2f} deg (upper), "
        f"{metrics['trailing_lower_deg']:.2f} deg (lower)"
    )
    print(
        f"Chord: {metrics['chord_length']:.4f} | "
        f"Pitch: {CASCADE_PITCH:.4f} | "
        f"Solidity (c/S): {metrics['solidity']:.4f}"
    )
    print(
        f"Throats: W_in={metrics['entry_width']:.4f}, "
        f"W_out={metrics['exit_width']:.4f}, "
        f"W_out/W_in={metrics['passage_ratio']:.4f}"
    )