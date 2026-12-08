"""Named random streams derived from one seed (realism layer).

Every stochastic model draws from its own stream, `Rng(seed).stream("imu")`, so turning one
effect off (or adding a new one) never changes the draws another effect sees. A stream's
generator depends only on (seed, name): SeedSequence(seed, spawn_key=(crc32(name),)).
Never use the global np.random state in the realism layer.
"""
import zlib

import numpy as np


class Rng:
    def __init__(self, seed=None):
        """seed: int, or None to draw a fresh one (logged by the caller through .seed)."""
        self.seed = int(np.random.SeedSequence().entropy % 2**32) if seed is None else int(seed)

    def stream(self, name):
        """A fresh, independent generator for `name` (same name -> same draws)."""
        return np.random.default_rng(np.random.SeedSequence(self.seed, spawn_key=(zlib.crc32(name.encode()),)))
