"""Helpers for dashboard graph gaps and cursor-centered zoom."""
from statistics import median


def gap_threshold_seconds(points):
    """Infer a conservative missing-data gap from sample spacing.

    Live dashboard points are recorded every 30 s; server history can have
    another cadence. Ignore sub-second merge jitter and bound the heuristic to 15–180 s.
    """
    gaps = [(b[0] - a[0]).total_seconds() for a, b in zip(points, points[1:])]
    positive = [gap for gap in gaps if gap >= 1.0]
    typical = median(positive) if positive else 30.0
    return max(15.0, min(180.0, 3.0 * typical))


def gap_indexes(points):
    """Return indexes of points whose preceding time interval appears missing."""
    threshold = gap_threshold_seconds(points)
    return [i for i in range(1, len(points))
            if (points[i][0] - points[i - 1][0]).total_seconds() > threshold]


def darken_hex(color, factor=0.55):
    color = color.lstrip("#")
    if len(color) != 6:
        raise ValueError("expected a six-digit RGB color")
    return "#" + "".join(f"{round(int(color[i:i + 2], 16) * factor):02x}"
                          for i in (0, 2, 4))


def zoom_limits(current, center, factor, full, min_span):
    """Scale limits around the pointer while keeping them within full view."""
    low, high = sorted(current)
    full_low, full_high = sorted(full)
    full_span = full_high - full_low
    if full_span <= 0:
        return full_low, full_high
    width = min(full_span, max(min_span, (high - low) * factor))
    center = max(low, min(high, center))
    fraction = (center - low) / (high - low) if high > low else 0.5
    new_low = center - fraction * width
    new_low = max(full_low, min(full_high - width, new_low))
    return new_low, new_low + width
