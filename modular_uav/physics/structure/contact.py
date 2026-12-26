"""Where cages touch each other or the ground (`structure: elastic`). Level: L1. This file says which
pairs can touch; batch/joints.py finds the contacts and their forces.

    ground     every node of a cage closer to the ground than the rod's radius
    rod - rod  two pieces of rod of different modules closer than their radii
    face       two modules that will share a face, before they dock: the face is a plane

Modules that touch once docked (dock/contact.py) have no rod contact, because their rods end up in the same place.
Until they dock, the face keeps them apart: a snap can be missed, and the neighbours would slide through each other.
With n the direction from the first module to the second one's slot, the pair is pushed apart along n when the second
is closer than its docked distance, as long as it is in front of the face. Cages that share only a vertex or two
(tetra, dodeca) have no face to stop them, and pass each other freely until they dock, as with `compliant`.
"""
import numpy as np


class Contacts:
    def __init__(self, frames, apart, welds):
        """apart: pairs of modules without rod contact. welds: (i, j, ...), whose faces keep them apart until docked."""
        n = len(frames.mass)
        self.apart = np.zeros((n, n), bool)
        self.face = np.full((n, n), -1)
        for i, j in apart:
            self.apart[i, j] = self.apart[j, i] = True
        for k, (i, j, *_) in enumerate(welds):
            self.face[min(i, j), max(i, j)] = k
