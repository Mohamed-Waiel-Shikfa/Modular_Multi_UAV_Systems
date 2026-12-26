"""The plans of the physics: what stays the same during a flight. What runs in a step is in modular_uav/batch.

vehicle.py holds the modules' coefficients as arrays, actuators.py what sets one motor and battery apart from the next, air/ the
constants of rotors, jets and wind, structure/ cages, welds and latches. cfd/ is the Navier–Stokes solver. result.py is what a
step worked out, for whoever records or draws it."""
