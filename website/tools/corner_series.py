"""Align runs of the three controllers by how far along the route the ball is."""
import numpy as np


def progress_along(route, xy):
    """Path progress s (m) and signed cross-track (m, left of travel positive) of each point in xy."""
    route = np.asarray(route, float)
    xy = np.atleast_2d(np.asarray(xy, float))
    a, b = route[:-1], route[1:]
    seg = b - a
    L = np.linalg.norm(seg, axis=1)
    s0 = np.concatenate([[0.0], np.cumsum(L)])[:-1]
    d = xy[:, None, :] - a[None]
    u = np.clip((d * seg[None]).sum(2) / np.maximum(L, 1e-12) ** 2, 0, 1)
    foot = a[None] + u[..., None] * seg[None]
    dist = np.linalg.norm(xy[:, None] - foot, axis=2)
    k = dist.argmin(1)
    i = np.arange(len(xy))
    s = s0[k] + u[i, k] * L[k]
    t = seg[k] / L[k, None]
    r = xy - foot[i, k]
    cross = t[:, 0] * r[:, 1] - t[:, 1] * r[:, 0]
    return s, cross


def first_pass(s):
    """Indices where s reaches a new maximum: the ball's first pass through each point of the route."""
    s = np.asarray(s, float)
    run_max = np.maximum.accumulate(s)
    keep = np.concatenate([[True], s[1:] > run_max[:-1]])
    return np.flatnonzero(keep)


def resample_on_progress(s, signals, grid_s):
    """Each signal sampled on grid_s using the first pass; past either end it holds the end value."""
    k = first_pass(s)
    return {name: np.interp(grid_s, np.asarray(s)[k], np.asarray(v, float)[k]) for name, v in signals.items()}
