import math
import numpy as np

def rotation(q):
    a = np.array([q.x, q.y, q.z, q.w])
    n = np.linalg.norm(a)
    if not 0.98 < n < 1.02:
        raise ValueError("bad orientation")
    x, y, z, w = a / n
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def square_center(pts, side):
    '''Fit the longest complete face, using an L corner when visible.'''
    chord = pts[-1]-pts[0]
    span = np.linalg.norm(chord)
    if not .87*side < span < 1.53*side:
        return
    normal = np.array([-chord[1], chord[0]])/span
    gaps = np.abs((pts-pts[0]) @ normal)
    k = np.argmax(gaps)
    edge = pts
    if gaps[k] > .055:
        first, second = pts[:k+1], pts[k:]
        edge = max((first, second), key=lambda e: np.linalg.norm(e[-1]-e[0]))
    if len(edge) < 6:
        return
    mid = edge.mean(axis=0)
    axis = np.linalg.svd(edge-mid, full_matrices=False)[2][0]
    normal = np.array([-axis[1], axis[0]])
    if normal @ mid < 0:
        normal *= -1
    along = (edge-mid) @ axis
    if not .84*side < np.ptp(along) < 1.08*side:
        return
    if np.std((edge-mid) @ normal) > .022:
        return
    center = mid+axis*(along.min()+along.max())/2+normal*side/2
    local = (pts-center) @ np.column_stack((axis,normal))
    error = np.abs(local).max(axis=1)-side/2
    if np.sqrt(np.mean(error**2)) < .025 and np.max(np.abs(error)) < .065:
        return center

def detect(ranges, start, step, lo, hi, rot, side):
    """Project body scan onto horizontal plane. Require one unambiguous square."""
    d = np.asarray(ranges)
    idx = np.flatnonzero(np.isfinite(d) & (d >= lo) & (d <= hi))
    if len(idx) < 5:
        return
    theta = start + idx * step
    xy = np.column_stack((np.cos(theta), np.sin(theta))) * d[idx, None]
    xy = xy @ rot[:2, :2].T
    groups = np.split(xy, np.flatnonzero(np.linalg.norm(np.diff(xy, axis=0), axis=1) > .13)+1)
    if len(groups) > 1 and np.linalg.norm(xy[0]-xy[-1]) < .13:
        groups[0] = np.vstack((groups.pop(), groups[0]))
    hits = []
    for pts in groups:
        if len(pts) >= 6:
            c = square_center(pts, side)
            if c is not None:
                hits.append(c)
    if len(hits) == 1:
        return hits[0]
