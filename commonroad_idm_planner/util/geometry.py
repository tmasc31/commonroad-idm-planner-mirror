import math
from typing import Tuple
import numpy as np

import commonroad_route_planner.utility.polyline_operations.polyline_operations as pops


def wrap_to_pi(angle: float):
    """
    Wrap angle (radians) to the range [-π, π).
    """
    return (angle + math.pi) % (2 * math.pi) - math.pi


def get_idx_before_and_after_arclength(
    arc: np.ndarray,
    s: float
) -> Tuple[int, int]:
    """
    Get idx before and after a certain arc length of positional array a.
    :param a: (n, ) arc array
    :param s: arc length
    :return: Tuple[idx before, idx after]. Idxs may be identical
    """
    idx_before: int = -np.inf
    idx_after: int = np.inf
    for idx in range(arc.shape[0]):
        if arc[idx] - s <= 0 and idx > idx_before:
            idx_before = idx

        if arc[idx] - s >= 0 and idx < idx_after:
            idx_after = idx

    return idx_before, idx_after


def interpolate_1Darray_at_arclength(
    arc: np.ndarray,
    array: np.ndarray,
    s: float
) -> float:
    """
    Given an array and its arc, interpolate at arc length
    :param arc: (n,) arc array
    :param array: (n,) value array
    :param s: arc length
    :return: value at arc length
    """
    interpolated_value: float = None
    idx_before, idx_after = get_idx_before_and_after_arclength(
        arc=arc,
        s=s
    )
    if idx_before == idx_after:
        interpolated_value = array[idx_before]
    else:
        delta_val: float = array[idx_after] - array[idx_before]
        delta_s: float = arc[idx_after] - arc[idx_before]
        interpolated_value = array[idx_before] + (delta_val / delta_s) * (s - arc[idx_before])

    return interpolated_value

