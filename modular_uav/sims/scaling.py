"""Per-drone coefficients for mixed module types, shared by both backends.

Both upstream envs hold one set of drone coefficients (self.KF, self.KM, self.L, ...) and read
them inside per-drone methods (_physics(rpm, i), _groundEffect, _drag). PerDrone swaps drone i's
Froude-scaled values in while those upstream methods run (models/module.py gives the exponents),
and clips each drone's RPM to its own MAX_RPM. With one module type at scale 1 every value is the
upstream one, so the physics is unchanged.
"""
from contextlib import contextmanager
from types import SimpleNamespace

import numpy as np

from modular_uav.models.module import FROUDE
from modular_uav.physics import downwash
from modular_uav.physics.vehicle import RPM


class PerDrone:
    """Mixin, listed before the upstream aviary class. Call _setup_drones after the parent constructor."""

    def reset(self, *args, **kwargs):
        out = super().reset(*args, **kwargs)
        self._last_motor_rpm = np.zeros((self.NUM_DRONES, 4))
        if getattr(self, "_advanced", None) is not None:
            self._advanced.reset()
        return out

    def _setup_drones(self, mtypes, kinds):
        """mtypes: {kind: ModuleType}; kinds: (N,) the kind of each drone."""
        base = {a: getattr(self, a) for a in FROUDE}
        self._coef, self._k = [], [mtypes[kind].scale for kind in kinds]
        for kind in kinds:
            t = mtypes[kind]
            c = {a: base[a] * t.scale ** e for a, e in FROUDE.items()}
            c["MAX_RPM"] = np.sqrt(self.THRUST2WEIGHT_RATIO * t.mass * self.G / (4 * c["KF"]))
            self._coef.append(c)
        self._base_coefficients = {a: getattr(self, a) for a in self._coef[0]}
        self._coefficient_kinds = list(kinds)
        self._active_coefficients = None
        self._rpm_limits = np.array([c["MAX_RPM"] for c in self._coef])[:, None]
        self._configured_implementation = None
        self._dw_kernel = None
        self._configure_implementation()

    def _configure_implementation(self):
        mode = self.cfg.physics_implementation
        self._fast_uniform = mode != "regular" and all(k == 1 for k in self._k)
        self._fast_scaling = mode != "regular" and self.cfg.aero == "regularised"
        if self._dw_kernel is not None:
            self._dw_kernel.close()
        self._dw_kernel = None
        if self._fast_scaling:
            from modular_uav.physics.batched import DownwashKernel
            workers = self.cfg.physics_workers if mode == "optimised_threads" else 1
            self._dw_kernel = DownwashKernel(self._coef, self._k, self.cfg, self, workers)
        self._configured_implementation = mode

    def _activate_coefficients(self, i):
        kind = self._coefficient_kinds[i]
        if self._active_coefficients != kind:
            for a, v in self._coef[i].items():
                setattr(self, a, v)
            self._active_coefficients = kind

    def _restore_coefficients(self):
        if self._active_coefficients is not None:
            for a, v in self._base_coefficients.items():
                setattr(self, a, v)
            self._active_coefficients = None

    def step(self, action):
        if self.cfg.physics_implementation != self._configured_implementation:
            self._configure_implementation()
        try:
            return super().step(action)
        finally:
            self._restore_coefficients()

    def close(self):
        try:
            if getattr(self,'_advanced',None) is not None:
                self._advanced.close()
            if self._dw_kernel is not None:
                self._dw_kernel.close()
        finally:
            super().close()

    @contextmanager
    def _drone(self, i):
        saved = {a: getattr(self, a) for a in self._coef[i]}
        for a, v in self._coef[i].items():
            setattr(self, a, v)
        try:
            yield
        finally:
            for a, v in saved.items():
                setattr(self, a, v)

    def drone(self, i, mtype, rotors):
        """Drone i for the controllers: M, J, KF, KM, MAX_RPM, L, PROP_RADIUS, ROTORS (scaled), G."""
        c = self._coef[i]
        return SimpleNamespace(M=mtype.mass, J=mtype.J, KF=c["KF"], KM=c["KM"], MAX_RPM=c["MAX_RPM"], L=c["L"],
                               PROP_RADIUS=c["PROP_RADIUS"], ROTORS=rotors * mtype.scale, G=self.G)

    def _physics(self, rpm, nth_drone):
        realism = getattr(self, "_realism", None)
        advanced = getattr(self, "_advanced", None)
        if nth_drone == 0:
            if realism is not None:
                self._updateAndStoreKinematicInformation()
                kin = realism.truth(*self._truth(), self._physics_dt)
                realism.prepare(self._current_rpm, kin, self._physics_dt)
                self._aero_previous_rpm = getattr(self, "_last_motor_rpm", np.zeros_like(self._current_rpm))
                self._motor_rpm = realism.viz["omega"] / RPM if realism.act is not None else self._current_rpm
            if advanced is not None:
                advanced.prepare(self._current_rpm, realism)
                if realism is not None:
                    realism.viz["aero_force"] += advanced.aero_force
                    if advanced.flow is not None:
                        realism.viz["velocity_at"] = advanced.velocity_at
        if realism is None:
            self._rotor_physics(rpm, nth_drone)
        else:
            # The realism engine owns the rotor thrust. With aero upstream or regularised the engine stays in its
            # *_GND_DRAG_DW mode, so upstream step() still calls _groundEffect, _drag and _downwash once after
            # this _physics (BaseAviary.step); the overrides below feed them the lagged rotor speeds.
            self._apply_realism_wrench(nth_drone, realism.wrench[nth_drone])
        if advanced is not None:
            self._apply_advanced_wrench(nth_drone, advanced.wrench[nth_drone])
        if realism is not None and nth_drone == self.NUM_DRONES - 1:
            self._last_motor_rpm = self._motor_rpm

    @contextmanager
    def _previous_motor_speed(self):
        # Upstream aero uses the preceding rotor speeds for drag and downwash.
        # Keep its action buffer intact after the callback.
        previous = getattr(self, "_aero_previous_rpm", None)
        if previous is None:
            yield
            return
        original = self.last_clipped_action
        self.last_clipped_action = previous
        try:
            yield
        finally:
            self.last_clipped_action = original

    def _rotor_physics(self, rpm, nth_drone):
        if self._fast_uniform:
            return super()._physics(rpm, nth_drone)
        if self._fast_scaling:
            self._activate_coefficients(nth_drone)
            return super()._physics(rpm, nth_drone)
        with self._drone(nth_drone):
            return super()._physics(rpm, nth_drone)

    def _groundEffect(self, rpm, nth_drone):
        if getattr(self, "_realism", None) is not None:
            rpm = self._motor_rpm[nth_drone]
        if self._fast_uniform:
            return super()._groundEffect(rpm, nth_drone)
        if self._fast_scaling:
            self._activate_coefficients(nth_drone)
            return super()._groundEffect(rpm, nth_drone)
        with self._drone(nth_drone):
            return super()._groundEffect(rpm, nth_drone)

    def _drag(self, rpm, nth_drone):
        if getattr(self, "_realism", None) is not None:
            rpm = self._aero_previous_rpm[nth_drone]
        if self._fast_uniform:
            return super()._drag(rpm, nth_drone)
        if self._fast_scaling:
            self._activate_coefficients(nth_drone)
            return super()._drag(rpm, nth_drone)
        with self._drone(nth_drone):
            return super()._drag(rpm, nth_drone)

    def _preprocessAction(self, action):
        a = np.reshape(action, (self.NUM_DRONES, 4))
        if self.cfg.physics_implementation != "regular":
            self._current_rpm = np.clip(a, 0, self._rpm_limits)
        else:
            self._current_rpm = np.vstack([np.clip(a[i], 0, c["MAX_RPM"]) for i, c in enumerate(self._coef)])
        return self._current_rpm

    def _dw_force(self, nth_drone):
        """N, regularised downwash on drone nth_drone from every drone above it (each with its own coefficients)."""
        rpm = getattr(self, "_aero_previous_rpm", self.last_clipped_action)
        if self.cfg.physics_implementation != "regular":
            # Upstream evaluates receivers in index order. Rebuild once per physics tick,
            # including tick zero after reset, with the SAME previous RPMs as upstream.
            if nth_drone == 0:
                self._batched_dw = self._dw_kernel(self.pos, rpm)
            return float(self._batched_dw[nth_drone])
        F = 0.0
        for i in range(self.NUM_DRONES):
            if i == nth_drone:
                continue
            dz = self.pos[i, 2] - self.pos[nth_drone, 2]
            dxy = np.linalg.norm(self.pos[i, :2] - self.pos[nth_drone, :2])
            with self._drone(i):
                thrust = self.KF * np.sum(rpm[i] ** 2)
                F += float(downwash.force(dz, dxy, self, thrust, self.cfg, k_upper=self._k[i], k_lower=self._k[nth_drone]))
        return F
