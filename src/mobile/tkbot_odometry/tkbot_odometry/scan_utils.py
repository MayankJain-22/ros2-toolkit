# Copyright 2026 Mayank Jain
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Pure-Python utilities for filtering and querying LaserScan sectors."""

import math
from typing import Optional, Sequence

from tk_utils.angles import wrap_angle


def is_valid_range(r: float, range_min: float, range_max: float) -> bool:
    """Return True if r is finite and within [range_min, range_max]."""
    return math.isfinite(r) and range_min <= r <= range_max


def sector_min_range(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    sector_start: float,
    sector_end: float,
    range_min: float = 0.0,
    range_max: float = float('inf'),
) -> Optional[float]:
    """Return the minimum valid range within [sector_start, sector_end] (rad), or None."""
    if not ranges or angle_increment == 0.0:
        return None

    start = wrap_angle(sector_start)
    end = wrap_angle(sector_end)
    wraps = start > end

    best: Optional[float] = None
    for idx, dist in enumerate(ranges):
        if not is_valid_range(dist, range_min, range_max):
            continue

        angle = wrap_angle(angle_min + idx * angle_increment)
        in_sector = (angle >= start or angle <= end) if wraps else (start <= angle <= end)
        if in_sector and (best is None or dist < best):
            best = dist

    return best
