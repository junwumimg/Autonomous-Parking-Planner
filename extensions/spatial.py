"""Lossless, static square quadtree over a byte raster."""
from array import array
import sys

import numpy as np


class Quad:
    # Non-negative entries are leaf values. Negative entries point to four children.
    def __init__(self, raster):
        n, w = raster.shape
        if n != w or n < 1 or n & (n-1) or raster.dtype not in (np.uint8, np.uint64):
            raise ValueError("expected square power-of-two uint8 or uint64 raster")
        self.n = n
        self.nodes = array("i" if raster.dtype == np.uint8 else "q", [0])

        def split(i, tile):
            value = int(tile[0, 0])
            if len(tile) == 1 or (tile == value).all():
                self.nodes[i] = value
                return
            first = len(self.nodes)
            self.nodes[i] = -first
            self.nodes.extend([0]*4)
            h = len(tile)//2
            for k in range(4):
                x, y = k % 2 * h, k // 2 * h
                split(first+k, tile[y:y+h, x:x+h])
        split(0, raster)

    def leaf(self, x, y):
        if not (0 <= x < self.n and 0 <= y < self.n):
            raise IndexError((x, y))
        i, side = 0, self.n
        while self.nodes[i] < 0:
            side //= 2
            i = -self.nodes[i] + int(bool(x & side)) + 2*int(bool(y & side))
        return x//side*side, y//side*side, side, self.nodes[i]

    def __getitem__(self, yx):
        y, x = yx
        return self.leaf(x, y)[3]

    @property
    def storage(self):
        return sys.getsizeof(self.nodes)
