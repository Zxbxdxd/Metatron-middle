"""Resolve coaxial, separately meshed solids joined at planar caps.

A single largest radius per height would introduce a fictitious taper below a
shoulder. Use connectivity, preserve both radii at a junction and remove
only the coincident internal disks. Reject gaps and non-manifold pieces.
"""

from collections import Counter, defaultdict

import numpy as np

from .meridian import Meridian


def spherical_samples(rel, outer, span):
    """Two rings of a short cylinder can have identical circumradii."""
    if len(rel) < 12 or max(span) / min(span) >= 1.025:
        return False
    radius = float(np.median(outer))
    if np.max(abs(outer - radius)) >= min(0.00035, 0.02 * radius):
        return False
    return bool(all(np.any(abs(rel[:, axis]) < 0.48 * radius) for axis in range(3)))


def _chain(ids, neighbors, xyz, radius):
    pole = [i for i in ids if radius[i] < 1.0e-6]
    if len(pole) != 2:
        return None
    pole.sort(key=lambda i: xyz[i, 2])
    # A ring is identified by height AND radius, not either one alone.
    buckets = defaultdict(list)
    for i in ids:
        key = (round(float(xyz[i, 2]), 6), round(float(radius[i]), 6))
        buckets[key].append(i)
    if not 4 <= len(buckets) <= 64:
        return None
    group = {i: key for key, items in buckets.items() for i in items}
    graph = defaultdict(set)
    for i in ids:
        graph[group[i]].update(group[j] for j in neighbors[i] if group[j] != group[i])
    start, end = (group[i] for i in pole)
    profile = []
    worst = 0.0
    seen = set()
    here = start
    while here not in seen:
        seen.add(here)
        indexes = buckets[here]
        part = xyz[indexes]
        r = radius[indexes]
        height = float(part[:, 2].mean())
        if here in (start, end):
            if len(indexes) != 1 or len(graph[here]) != 1:
                return None
            profile.append([0.0, height])
        else:
            if len(indexes) < 16 or len(graph[here]) != 2 or min(r) < 1.0e-5:
                return None
            angles = np.sort(np.arctan2(part[:, 1], part[:, 0]))
            gap = np.diff(np.r_[angles, angles[0] + 2 * np.pi])
            if np.max(gap) > 2.10 * np.pi / len(angles) or np.min(
                gap
            ) < 1.90 * np.pi / len(angles):
                return None
            # A complete ring has an edge to both angular neighbours.
            ix = np.argsort(np.arctan2(part[:, 1], part[:, 0]))
            if any(
                indexes[ix[j - 1]] not in neighbors[indexes[ix[j]]]
                for j in range(len(ix))
            ):
                return None
            worst = max(
                worst,
                float(
                    max(r) * (1.0 - np.cos(0.5 * max(gap)))
                    + np.ptp(r)
                    + np.ptp(part[:, 2])
                    + 3.0e-6
                ),
            )
            profile.append([float(np.mean(r)), height])
        if here == end:
            break
        nxt = graph[here] - seen
        if len(nxt) != 1:
            return None
        here = next(iter(nxt))
    p = np.array(profile)
    if (
        here != end
        or len(seen) != len(buckets)
        or np.any(np.diff(p[:, 1]) < -1.0e-6)
        or p[-1, 1] - p[0, 1] < 0.0002
        or abs(p[1, 1] - p[0, 1]) > 1.0e-6
        or abs(p[-1, 1] - p[-2, 1]) > 1.0e-6
        or np.any(np.linalg.norm(np.diff(p, axis=0), axis=1) < 0.0001)
    ):
        return None
    return p, worst


def joined_profile(lines, vertices, center):
    """Recognize a stack only if independent closed meshes meet at disks."""
    if len(vertices) > 12000:
        return None
    xyz = np.asarray(vertices, float).copy()
    xyz[:, :2] -= center[:2]
    radius = np.linalg.norm(xyz[:, :2], axis=1)
    if np.sum(radius < 1.0e-6) < 4:
        return None
    edges = Counter()
    neighbors = defaultdict(set)
    for line in lines:
        e = line.split()
        if not e or e[0] != b"f":
            continue
        if len(e) not in (4, 5):
            return None
        ids = [int(w.partition(b"/")[0]) - 1 for w in e[1:]]
        if min(ids) < 0 or max(ids) >= len(xyz) or len(set(ids)) != len(ids):
            return None
        for a, b in zip(ids, ids[1:] + [ids[0]], strict=True):
            edges[(a, b)] += 1
            neighbors[a].add(b)
            neighbors[b].add(a)
    if len(neighbors) != len(vertices) or any(
        n != 1 or edges.get((b, a)) != 1 for (a, b), n in edges.items()
    ):
        return None
    pool = set(neighbors)
    parts = []
    while pool:
        todo = [pool.pop()]
        component = set(todo)
        while todo:
            linked = pool.intersection(neighbors[todo.pop()])
            pool.difference_update(linked)
            component.update(linked)
            todo.extend(linked)
        found = _chain(sorted(component), neighbors, xyz, radius)
        if not found:
            return None
        parts.append(found)
    if not 2 <= len(parts) <= 12:
        return None
    parts.sort(key=lambda x: x[0][0, 1])
    shape, error = parts[0]
    for following, err in parts[1:]:
        delta = abs(following[0, 1] - shape[-1, 1])
        if delta > 1.0e-6:
            return None
        error = max(error, err) + float(delta)
        same = abs(shape[-2, 0] - following[1, 0]) < 1.0e-6
        shape = np.vstack((shape[:-1], following[(2 if same else 1) :]))
    if np.min(np.linalg.norm(np.diff(shape, axis=0), axis=1)) < 1.0e-6:
        return None
    return Meridian(shape, error)


def visibility(rows, surface):
    """ROI masks are object-frame boxes. CAD is never measured finger contact."""
    unknown = []
    for row in rows:
        point = np.asarray(row["point_object_m"], float)
        tol = float(row["tolerance_m"])
        indices = []
        for i, limits in enumerate(surface.occlusion):
            lo, hi = np.asarray(limits, float)
            if np.linalg.norm(point - np.clip(point, lo, hi)) <= tol:
                indices.append(i)
        row["observation"] = {
            "visibility": "occluded_unknown" if indices else "cad_only",
            "occlusion_indices": indices,
            "measured_contact": None,
        }
        if indices:
            unknown.append(row["digit"])
    return sorted(set(unknown))


def enclosing_box(scene):
    """Analytic rejection applies only to an explicitly solid rectangular keepout."""
    for item in scene.obstacles:
        if item.get("cylinder") or item.get("allow_contact"):
            continue
        lo, hi = np.asarray(item["bounds_object_m"], float)
        if np.all(lo < scene.surface.bounds[0] - 0.004) and np.all(
            hi > scene.surface.bounds[1] + 0.004
        ):
            return item["id"]
    return None
