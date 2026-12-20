def box_entry(x, y, dx, dy, box, limit):
    """First ray parameter in a closed rectangle, between zero and limit."""
    x1, y1, x2, y2 = box
    enter, leave = 0.0, limit
    for origin, delta, low, high in ((x, dx, x1, x2), (y, dy, y1, y2)):
        if abs(delta) < 1e-12:
            if not low <= origin <= high:
                return None
            continue
        t1, t2 = (low - origin) / delta, (high - origin) / delta
        enter = max(enter, min(t1, t2))
        leave = min(leave, max(t1, t2))
        if enter > leave:
            return None
    return enter
