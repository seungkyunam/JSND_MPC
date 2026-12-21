"""Reference-path geometry helpers used by the optimizer."""

import numpy as np


def gradient(values, coordinates):
    """Fast equivalent of ``np.gradient(values, coordinates, axis=0)``."""
    out = np.empty_like(values)
    delta = np.diff(coordinates)
    left, right = delta[:-1], delta[1:]
    a = -right / (left * (left + right))
    b = (right - left) / (left * right)
    c = left / (right * (left + right))
    if values.ndim == 2:
        a, b, c = a[:, None], b[:, None], c[:, None]
    out[1:-1] = a * values[:-2] + b * values[1:-1] + c * values[2:]
    out[0] = (values[1] - values[0]) / delta[0]
    out[-1] = (values[-1] - values[-2]) / delta[-1]
    return out
