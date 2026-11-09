# SPDX-License-Identifier: Apache-2.0
"""Absolute joint calibration and its inverse, independent of ROS and hardware."""

from dataclasses import dataclass
import math
from numbers import Integral


@dataclass(frozen=True)
class JointMapping:
    """follower[i] = signs[i] * leader[order[i]] + offsets[i].

    Relative command signs need not describe an absolute calibration. Supply a
    separately calibrated mapping for synchronization when those differ.
    """

    order: tuple = tuple(range(7))
    signs: tuple = (1.0,) * 7
    offsets: tuple = (0.0,) * 7

    def __post_init__(self):
        for name in ("order", "signs", "offsets"):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        n = len(self.order)
        if (not n or any(isinstance(i, bool) or not isinstance(i, Integral) for i in self.order)
                or sorted(self.order) != list(range(n))):
            raise ValueError("joint order must be a permutation of 0..N-1")
        if (len(self.signs) != n or any(isinstance(s, bool) or s not in (-1, 1) for s in self.signs)):
            raise ValueError("joint signs must contain N values of -1 or 1")
        if len(self.offsets) != n or not all(math.isfinite(x) for x in self.offsets):
            raise ValueError("joint offsets must contain N finite values")

    def _values(self, values):
        values = tuple(values)
        if len(values) != len(self.order) or not all(math.isfinite(x) for x in values):
            raise ValueError("positions must contain N finite values")
        return values

    def forward(self, leader):
        leader = self._values(leader)
        return tuple(s * leader[j] + b for j, s, b in zip(self.order, self.signs, self.offsets))

    def inverse(self, follower):
        follower = self._values(follower)
        leader = [0.0] * len(self.order)
        for i, (j, s, b) in enumerate(zip(self.order, self.signs, self.offsets)):
            leader[j] = (follower[i] - b) / s
        return tuple(leader)
