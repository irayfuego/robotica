"""Observacion de objetivos geometricos en LaserScan. Sin control de motores."""
import math


def clusters(ranges, angle_min, increment, range_min, range_max):
    vals = (angle_min, increment, range_min, range_max)
    if (not all(math.isfinite(v) for v in vals) or increment == 0
            or range_min < 0 or range_max <= range_min or len(ranges) < 3
            or len(ranges) > 10000 or abs(increment)*len(ranges) > 2*math.pi+0.1):
        raise ValueError("Metadatos invalidos")
    groups, current = [], []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not range_min <= r <= range_max:
            if current:
                groups.append(current)
                current = []
            continue
        a = angle_min + i*increment
        p = (r*math.cos(a), r*math.sin(a))
        if current and math.dist(current[-1][1], p) > 0.18:
            groups.append(current)
            current = []
        current.append((i, p))
    if current:
        groups.append(current)
    full = abs(abs(increment)*len(ranges)-2*math.pi) <= abs(increment)*1.5
    if (full and len(groups) > 1 and groups[0][0][0] == 0
            and groups[-1][-1][0] == len(ranges)-1
            and math.dist(groups[-1][-1][1], groups[0][0][1]) <= 0.18):
        groups[0] = groups[-1] + groups[0]
        groups.pop()
    result = []
    for g in groups:
        if len(g) < 3:
            continue
        pts = [p for _, p in g]
        # Evitar interpretar una pared extensa como objeto seguido.
        if max(math.dist(pts[0], p) for p in pts) > 0.8:
            continue
        result.append((sum(p[0] for p in pts)/len(pts),
                       sum(p[1] for p in pts)/len(pts)))
    return result


class Observer:
    def __init__(self, mode="follow", distance=0.8, max_age=0.5):
        if mode not in ("follow", "watch") or not math.isfinite(distance) or distance <= 0:
            raise ValueError("Configuracion invalida")
        if not math.isfinite(max_age) or max_age <= 0:
            raise ValueError("Edad invalida")
        self.mode, self.distance, self.max_age = mode, distance, max_age
        self.previous = None

    def abstain(self, reason):
        self.previous = None
        return {"status": "abstain", "reason": reason}

    def update(self, ranges, angle_min, increment, range_min, range_max, stamp, now):
        if (not math.isfinite(stamp) or not math.isfinite(now) or stamp <= 0
                or now < stamp or now-stamp > self.max_age):
            return self.abstain("stale")
        if self.previous and stamp <= self.previous[1]:
            return self.abstain("clock")
        try:
            candidates = clusters(ranges, angle_min, increment, range_min, range_max)
        except (ValueError, TypeError, OverflowError):
            return self.abstain("invalid")
        if not candidates:
            return self.abstain("lost")
        previous = self.previous
        if previous:
            candidates.sort(key=lambda p: math.dist(p, previous[0]))
            if math.dist(candidates[0], previous[0]) > 0.35:
                return self.abstain("lost")
            if len(candidates) > 1 and math.dist(candidates[1], previous[0]) - math.dist(candidates[0], previous[0]) < 0.2:
                return self.abstain("ambiguous")
        else:
            candidates.sort(key=lambda p: math.hypot(*p))
            if len(candidates) > 1 and math.hypot(*candidates[1])-math.hypot(*candidates[0]) < 0.25:
                return self.abstain("ambiguous")
        p = candidates[0]
        r, bearing = math.hypot(*p), math.atan2(p[1], p[0])
        approaching = None
        if previous and stamp-previous[1] <= self.max_age:
            approaching = (math.hypot(*previous[0])-r)/(stamp-previous[1]) > 0.15
        self.previous = p, stamp
        return {"status": "observed", "range": r, "bearing": bearing,
                "distance_error": r-self.distance if self.mode == "follow" else None,
                "approaching": approaching if self.mode == "watch" else None}
