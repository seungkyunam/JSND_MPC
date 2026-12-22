"""Apply the v3 constraint/continuation changes to a v2 controller tree: patch_v3.py <controller_pkg_dir>"""
import sys
from pathlib import Path

root = Path(sys.argv[1]) / 'controller'
p = root / 'mpc/integrated_mpc.py'
s = p.read_text()


def rep(old, new, cnt=1):
    global s
    assert s.count(old) == cnt, (old, s.count(old))
    s = s.replace(old, new)


rep("""    CONTINUATION_REASONS = ('deadline_exceeded', 'osqp:run time limit reached',
                            'osqp:maximum iterations reached', 'osqp:solved inaccurate')
    MAX_CONTINUATION_TICKS = 2          # at most 2 consecutive ticks (40 ms at 50 Hz)""",
"""    # v3: solver-level misses (QP infeasible after linearisation, post-solve envelope
    # check, braking pre-check) may also reuse the last verified plan; the plan is
    # re-verified against the current state, path, caps and friction limits below.
    # Input/path-envelope failures (tracking/heading/degenerate/invalid) still STOP.
    CONTINUATION_REASONS = ('deadline_exceeded', 'osqp:run time limit reached',
                            'osqp:maximum iterations reached', 'osqp:solved inaccurate',
                            'osqp:primal infeasible', 'constraint_violation',
                            'first_speed_bound_infeasible', 'braking_envelope_infeasible',
                            'nonlinear_prediction_outside_envelope',
                            'nonlinear_braking_envelope_violation')
    MAX_CONTINUATION_TICKS = 2          # default; Controller sets mpc_fallback_max_s*rate""")
rep("""        self.continuation = 0     # consecutive ticks served from that plan
        self.reset()""", """        self.continuation = 0     # consecutive ticks served from that plan
        self.max_continuation_ticks = self.MAX_CONTINUATION_TICKS
        theta = (np.arange(16)+.5)*2*np.pi/16
        self._brake_dirs = (np.sin(theta)[np.cos(theta) < 0], np.cos(theta)[np.cos(theta) < 0])
        self.reset()""")
old = s[s.index("    def _geometry_caps(self, path, safety_speed_cap):"):s.index("    def _reference(")]
s = s.replace(old, '''    def _brake_fraction(self, r):
        """Longitudinal fraction of D available at normalised lateral r=|a_y|/Y on
        the same inner 16-gon the QP enforces (1 at r=0, 0 at r>=1)."""
        sj, cj = self._brake_dirs
        x = (np.cos(np.pi/16) - np.outer(np.minimum(abs(r), 1.), sj))/cj
        return np.maximum(0., -x.max(axis=1))

    def _geometry_caps(self, path, safety_speed_cap):
        """v3 speed envelope: physical limits only.
        raw cap = min(operator, safety, sqrt(Y/|kappa|)); end of the supplied path = 0
        (path beyond it unknown); backward pass brakes at D reduced only by the lateral
        acceleration already used (friction polygon, same as the QP rows)."""
        c = self.config
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
        tangent = _gradient(path[:, :2], arc)
        yaw = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
        kappa = abs(_gradient(yaw, arc))
        caps = np.minimum(min(c.max_speed, safety_speed_cap),
                          np.sqrt(c.max_lateral_accel/np.maximum(kappa, 1e-6)))
        caps[-1] = 0.
        kmax = np.maximum(kappa[:-1], kappa[1:])
        ds = np.diff(arc)
        v2 = caps**2
        for i in range(len(caps)-2, -1, -1):
            frac = self._brake_fraction(np.array([v2[i+1]*kmax[i]/c.max_lateral_accel]))[0]
            v2[i] = min(v2[i], v2[i+1] + 2*c.max_decel*frac*ds[i])
        return arc, np.sqrt(v2)

''')
rep("(c.max_lateral_accel/np.sqrt(2.))*c.wheelbase", "c.max_lateral_accel*c.wheelbase", 2)
rep("""            if (lat > c.max_lateral_accel/np.sqrt(2.)+1e-3
                    or (accel""", """            if (lat > c.max_lateral_accel+1e-3
                    or (accel""")
rep("""        if getattr(self, '_context', None) is not None:
            old_path, old_cap = self._context
            if old_cap != safety_speed_cap or not np.array_equal(old_path, context[0]):
                self.plan = None""", """        if getattr(self, '_context', None) is not None:
            # A changed obstacle cap drops the plan. A shifted local window of the same
            # path does not; continuation re-checks the plan against the current path.
            if self._context[1] != float(safety_speed_cap):
                self.plan = None""")
rep("if plan is None or self.continuation >= self.MAX_CONTINUATION_TICKS:",
    "if plan is None or self.continuation >= self.max_continuation_ticks:")
rep("if age > (self.MAX_CONTINUATION_TICKS+1)*c.dt:", "if age > (self.max_continuation_ticks+1)*c.dt:")
rep("""            idx = np.argmin(np.linalg.norm(projection-end_xy, axis=1))""", """            idx = np.argmin(np.linalg.norm(projection-end_xy, axis=1))
            # The remaining plan reference must still lie on the current path
            # (avoidance path switch -> STOP), same position tolerance as the state.
            off = plan['reference'][stage:, None, :2]-path[:-1]
            fr = np.clip(np.sum(off*segments, axis=2)/np.sum(segments**2, axis=1), 0., 1.)
            if np.linalg.norm(off-fr[:, :, None]*segments, axis=2).min(axis=1).max() > pos_tol:
                return None""")
p.write_text(s)

c = root / 'combined/src/Controller.py'
s = c.read_text()
rep("""        self.mpc_fallback_max_ticks = int(mpc_fallback_max_ticks)
""", """        self.mpc_fallback_max_ticks = int(mpc_fallback_max_ticks)
        if lateral_controller == "MPC" and mpc_speed_source == "integrated":
            # integrated: verified-plan continuation budget = same mpc_fallback_max_s
            lateral_mpc.max_continuation_ticks = max(0, self.mpc_fallback_max_ticks)
""")
c.write_text(s)
print('patched', root)

# v3: the nonlinear envelope check measures distance/heading to the PATH (cross-track at the
# projected location), not to the time-indexed reference sample. The time-indexed check
# rejected plans that only ran behind/ahead of the nominal speed samples (along-track lag
# of an accelerating plan, 1 m at corner entry) although they stayed on the path.
s = p.read_text()
rep("""                if (np.max(coupled) > 1.+1e-3 or np.min(predicted[:, 3]) < -1e-4
                        or np.max(lat) > c.max_lateral_accel+1e-3
                        or np.max(np.linalg.norm(predicted[:, :2]-ref[:, :2], axis=1)) > c.max_tracking_error
                        or np.max(abs(predicted[:, 2]-ref[:, 2])) > c.max_heading_error):
                    return self._fail('nonlinear_prediction_outside_envelope', previous_steering, started)
                # Verify the nonlinear trajectory against the profile at its actual
                # projected locations, not only the nominal reference samples.
                offsets = predicted[1:, None, :2] + state[:2] - origins
                fractions = np.clip(np.sum(offsets*segments, axis=2)/lengths2, 0., 1.)
                distances = np.sum((offsets-fractions[:, :, None]*segments)**2, axis=2)
                indices = np.argmin(distances, axis=1)
""", """                # Project the nonlinear trajectory onto the path (cross-track, path heading).
                offsets = predicted[1:, None, :2] + state[:2] - origins
                fractions = np.clip(np.sum(offsets*segments, axis=2)/lengths2, 0., 1.)
                distances = np.sum((offsets-fractions[:, :, None]*segments)**2, axis=2)
                indices = np.argmin(distances, axis=1)
                cross = np.sqrt(distances[np.arange(n), indices])
                heading = (predicted[1:, 2]-seg_yaw[indices]+np.pi) % (2*np.pi)-np.pi
                if (np.max(coupled) > 1.+1e-3 or np.min(predicted[:, 3]) < -1e-4
                        or np.max(lat) > c.max_lateral_accel+1e-3
                        or np.max(cross) > c.max_tracking_error
                        or np.max(abs(heading)) > c.max_heading_error):
                    return self._fail('nonlinear_prediction_outside_envelope', previous_steering, started)
                # Verify the nonlinear trajectory against the profile at its actual
                # projected locations, not only the nominal reference samples.
""")
rep("""            origins = path[:-1, :2][valid]
""", """            origins = path[:-1, :2][valid]
            seg_yaw = np.arctan2(segments[:, 1], segments[:, 0])
""")
p.write_text(s)
print('patched nonlinear check')
