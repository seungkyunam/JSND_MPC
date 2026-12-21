#!/usr/bin/env python3

import dataclasses
import logging

import numpy as np

from visualization_msgs.msg import Marker, MarkerArray

from controller.mpc.pose_prediction import PosePrediction


class Controller:
    """ROS-independent orchestration and safety handling for integrated LTV-MPC."""

    def __init__(self,
                t_clip_min,
                t_clip_max,
                m_l1,
                q_l1,

                curvature_factor,

                KP,
                KI,
                KD,
                heading_error_thres,
                steer_gain_for_speed,

                future_constant,

                speed_lookahead,
                lat_err_coeff,
                acc_scaler_for_steer,
                dec_scaler_for_steer,
                start_scale_speed,
                end_scale_speed,
                downscale_factor,
                speed_lookahead_for_steer,

                trailing_gap,
                trailing_vel_gain,
                trailing_p_gain,
                trailing_i_gain,
                trailing_d_gain,
                blind_trailing_speed,
                static_min_standoff_m,
                static_resume_hysteresis_m,
                static_crawl_speed_mps,

                loop_rate,
                wheelbase,

                speed_factor_for_lat_err,
                speed_factor_for_curvature,

                speed_diff_thres,
                start_speed,
                start_curvature_factor,

                AEB_thres,

                converter,

                predict_pub=None,
                logger_info=logging.info,
                logger_warn=logging.warning,
                lateral_controller="PP",
                lateral_mpc=None,
                pose_to_rear_axle_m=0.0,
                mpc_cmd_max_lead_mps=0.5,
                mpc_cmd_accel_lead_mps=0.0,
                mpc_speed_source="integrated",
                mpc_plan_lateral_accel_limit=4.5,
                mpc_fallback_max_ticks=10,
                mpc_latency_comp_s=0.0,
                mpc_heading_robust=False,
                mpc_history_prediction=False,
                mpc_static_approach_decel_mps2=1.5,
                mpc_envelope_recovery_speed_mps=0.5,
                mpc_accel_jerk_mps3=0.0,
            ):

        # Parameters from manager
        self.t_clip_min = t_clip_min
        self.t_clip_max = t_clip_max
        self.m_l1 = m_l1
        self.q_l1 = q_l1
        self.speed_lookahead = speed_lookahead
        self.lat_err_coeff = lat_err_coeff
        self.acc_scaler_for_steer = acc_scaler_for_steer
        self.dec_scaler_for_steer = dec_scaler_for_steer
        self.start_scale_speed = start_scale_speed
        self.end_scale_speed = end_scale_speed
        self.downscale_factor = downscale_factor
        self.speed_lookahead_for_steer = speed_lookahead_for_steer

        # marker publisher injected by the manager (ROS2: a Node-created publisher)
        self.predict_pub = predict_pub

        # L1 dist calc param
        self.curvature_factor = curvature_factor

        self.speed_factor_for_lat_err = speed_factor_for_lat_err
        self.speed_factor_for_curvature = speed_factor_for_curvature

        self.KP = KP
        self.KI = KI
        self.KD = KD
        self.heading_error_thres = heading_error_thres
        self.steer_gain_for_speed = steer_gain_for_speed

        self.future_constant = future_constant

        self.trailing_gap = trailing_gap
        self.trailing_vel_gain = trailing_vel_gain
        self.trailing_p_gain = trailing_p_gain
        self.trailing_i_gain = trailing_i_gain
        self.trailing_d_gain = trailing_d_gain
        self.blind_trailing_speed = blind_trailing_speed
        self.static_min_standoff_m = static_min_standoff_m
        self.static_resume_hysteresis_m = static_resume_hysteresis_m
        self.static_crawl_speed_mps = static_crawl_speed_mps

        self.loop_rate = loop_rate
        self.AEB_thres = AEB_thres
        self.converter = converter

        # Parameters in the controller
        self.curr_steering_angle = 0
        self.idx_nearest_waypoint = None  # index of nearest waypoint to car
        self.track_length = None
        self.gap = None
        self.gap_should = None
        self.gap_error = None
        self.gap_actual = None
        self.v_diff = None
        self.i_gap = 0
        self.trailing_command = 2
        self.static_stop_latched = False
        self.speed_command = None
        self.last_valid_speed = 0
        self.curvature_waypoints = 0
        self.current_steer_command = 0
        self.yaw_rate = 0

        self.logger_info = logger_info
        self.logger_warn = logger_warn

        self.speed_diff_thres = speed_diff_thres
        self.start_speed = start_speed
        self.start_curvature_factor = start_curvature_factor

        self.wheelbase = wheelbase

        self.start_mode = False
        self.future_lat_err = 0.0
        self.future_lat_e_norm = 0.0
        self.boost_mode = False

        # The integrated speed-and-steering MPC is the only autonomous controller.
        if lateral_mpc is None:
            raise ValueError("Controller requires a configured integrated MPC solver")
        self.lateral_mpc = lateral_mpc
        self.pose_to_rear_axle_m = pose_to_rear_axle_m
        self.mpc_cmd_max_lead_mps = float(mpc_cmd_max_lead_mps)
        self.mpc_cmd_accel_lead_mps = float(mpc_cmd_accel_lead_mps)  # step 52, 0 = off
        self.mpc_result = None
        self.mpc_speed_diagnostics = {}
        self.mpc_trailing_cap = None
        self.mpc_static_approach_decel_mps2 = float(mpc_static_approach_decel_mps2)
        self.mpc_envelope_recovery_speed_mps = max(0.0, float(mpc_envelope_recovery_speed_mps))
        self.curr_applied_steering = 0.0
        self._mpc_last_status = None
        self.mpc_speed_cmd = None  # VESC speed setpoint integrated from MPC acceleration
        # Step 47: corner-exit acceleration ramps in at this jerk (0 = off). Braking is never limited.
        self.mpc_accel_jerk_mps3 = max(0.0, float(mpc_accel_jerk_mps3))
        self.mpc_applied_accel = 0.0
        self.mpc_cmd_lead = self.mpc_cmd_max_lead_mps  # step 53: lead actually applied last tick
        if mpc_speed_source != "integrated":
            raise ValueError("Only integrated MPC speed control is supported")
        self.mpc_speed_source = "integrated"
        self.mpc_plan_lateral_accel_limit = float(mpc_plan_lateral_accel_limit)
        self.mpc_fallback_max_ticks = int(mpc_fallback_max_ticks)
        # Pose/actuation dead time the MPC state is predicted over (PP: future_constant).
        self.mpc_latency_comp_s = max(0.0, float(mpc_latency_comp_s))
        self.mpc_heading_robust = bool(mpc_heading_robust)
        self.mpc_history_prediction = bool(mpc_history_prediction)
        self.pose_prediction = PosePrediction()
        self.mpc_fallback_ticks = 0
        self.mpc_stop_ticks = 0           # integrated: consecutive STOP ticks (soft-stop window)
        self.mpc_lat_cap_active = False   # physical a_lat check bound the plan speed this tick
        self.mpc_profile_cap_active = False  # mpc_profile operator ceiling bound this tick

    # ============================ Integrated MPC ============================
    STANDSTILL_NOISE_MPS = 0.02
    # Step 49 (real car 16:14 log, 7 hard STOPs in 42 s of autodrive): after VESC current
    # braking the wheel odom undershoots to -0.02..-0.3 m/s for a few ticks. The forward-only
    # integrated MPC treated that as invalid input -> immediate 0 setpoint (hard STOP) and the
    # restart stutter. Small negative odom is standstill; larger reverse speed still STOPs.
    REVERSE_ODOM_TOL_MPS = 0.3

    def reset_mpc_speed_command(self):
        """Next MPC command restarts from the measured speed (stop, FTG, input loss)."""
        self.mpc_speed_cmd = None
        self.mpc_applied_accel = 0.0
        self.mpc_cmd_lead = self.mpc_cmd_max_lead_mps

    def record_applied_steering(self, steering, published=True):
        """Manager feedback of the steering actually published (FTG / input-loss stop)."""
        if np.isfinite(steering):
            limit = self.lateral_mpc.config.max_steer
            self.curr_steering_angle = float(np.clip(steering, -limit, limit))
            self.current_steer_command = self.curr_steering_angle
            self.curr_applied_steering = self.curr_steering_angle
            if self.mpc_history_prediction and published:
                self.pose_prediction.record(self.curr_steering_angle)

    def _report_mpc_result(self):
        if self.mpc_result.status != self._mpc_last_status:
            if self.mpc_result.success and self.mpc_result.status != 'solved':
                self.logger_warn(f"[MPC] {self.mpc_result.status}")  # bounded plan continuation
            elif self.mpc_result.success:
                self.logger_info("[MPC] tracking local path")
            else:
                self.logger_warn(f"[MPC] STOP requested: {self.mpc_result.status}")
            self._mpc_last_status = self.mpc_result.status

    def _mpc_speed_command(self, result, measured):
        """Convert the MPC acceleration into the VESC speed setpoint.

        The solver keeps using measured odom speed as feedback.  For a configured
        first-order VESC response, v_dot=(v_cmd-v)/tau, invert that model here so
        the plant realizes the acceleration used by the MPC prediction.
        Bounds: never above the speed the MPC plan itself reaches in its horizon
        (already within the profile/curvature/max_speed caps), never more than
        mpc_cmd_max_lead_mps above the measured speed (anti-windup), never < 0.
        """
        self.mpc_speed_diagnostics = {'measured_mps': float(measured),
                                      'status': str(result.status)}
        if not result.success:
            # Soft STOP (step 32): a STOP while moving ramps the setpoint down at the MPC's
            # own max_decel for at most mpc_fallback_max_ticks, instead of a 0 setpoint
            # (VESC current braking -> stutter on every one-tick solver miss). A STOP that
            # lasts longer, or starts at standstill, commands 0 as before. simple_mux
            # estop/TTC and the not-engaged guard still force 0 downstream.
            if self._mpc_soft_stop(measured):
                cfg = self.lateral_mpc.config
                legacy = max(0.0, self.mpc_speed_cmd - cfg.max_decel * cfg.dt)
                response_target = max(0.0, measured - cfg.speed_response_tau_s * cfg.max_decel)
                self.mpc_speed_cmd = min(legacy, response_target) if cfg.speed_response_tau_s > 0. else legacy
                self.mpc_applied_accel = 0.0
                self.mpc_cmd_lead = self.mpc_cmd_max_lead_mps
                return self.mpc_speed_cmd
            self.reset_mpc_speed_command()
            return 0.0
        base = measured if self.mpc_speed_cmd is None else self.mpc_speed_cmd
        # Step 34: symmetric anti-windup. A soft-STOP ramp (or a lagging setpoint) must
        # not leave the base far below the measured speed: otherwise every solver miss
        # is a permanent speed loss recovered only at max_accel (cumulative slowdown
        # seen in step 32 vs 31). The MPC's own braking still acts through a*dt.
        base = max(base, measured - self.mpc_cmd_max_lead_mps)
        accel = float(result.acceleration)
        if self.mpc_accel_jerk_mps3 > 0.0 and accel > 0.0:
            # Step 47: positive acceleration rises at most jerk*dt per tick (smooth corner
            # exit); any deceleration request passes through unchanged.
            accel = min(accel, max(0.0, self.mpc_applied_accel)
                        + self.mpc_accel_jerk_mps3 * self.lateral_mpc.config.dt)
        # A verified fresh plan that asks to accelerate must not keep integrating
        # from a stale braking/fallback setpoint below the measured speed.  That
        # made the VESC continue braking for several ticks after the MPC had
        # switched to positive acceleration.  Rebase only fresh positive solves;
        # continuation, recovery, braking and STOP behaviour remain unchanged.
        if accel > 0.0 and result.status in ('solved', 'solved_late'):
            base = max(base, measured)
        self.mpc_applied_accel = accel
        cfg = self.lateral_mpc.config
        if cfg.speed_response_tau_s > 0.:
            command = measured + cfg.speed_response_tau_s * accel
        else:
            command = base + accel * cfg.dt
        # Step 52 (vehicle bag 18:20): on straights the 0.5 m/s lead clipped 62% of the
        # accelerating ticks (optimal 2.4 m/s^2, real 1.4-1.6, motor current p95 27 A).
        # A larger lead is allowed only while a fully solved plan accelerates and never
        # brakes inside its horizon; the plan peak / max_speed caps below still apply,
        # and braking_recovery, continuation, late/inexact and STOP keep the 0.5 lead.
        lead = self.mpc_cmd_max_lead_mps
        if (self.mpc_cmd_accel_lead_mps > lead and result.status in ('solved', 'solved_late') and accel > 0.0
                and self._plan_never_brakes(result.predicted[:, 3])):
            lead = self.mpc_cmd_accel_lead_mps
        elif result.status in ('solved', 'solved_late') and accel > 0.0 and self.mpc_cmd_lead > lead:
            # Step 53: still accelerating but the plan brakes later -> shrink the lead
            # gradually instead of 1.2 -> 0.5 in one tick (0.7 m/s setpoint drop at corner
            # exit). Plan peak / max_speed caps below still bound the command; any
            # decelerating tick or other status drops to the 0.5 lead immediately.
            lead = max(lead, self.mpc_cmd_lead
                       - self.ACCEL_LEAD_RAMP_MPS2 * self.lateral_mpc.config.dt)
        self.mpc_cmd_lead = lead
        upper = min(float(np.max(result.predicted[:, 3])), measured + lead,
                    self.lateral_mpc.config.max_speed)  # hard cap: remove solver tolerance
        self.mpc_speed_cmd = float(np.clip(command, 0.0, max(0.0, upper)))
        self.mpc_speed_diagnostics.update(
            optimal_accel_mps2=float(result.acceleration), applied_accel_mps2=accel,
            predicted_first_mps=float(result.speed),
            predicted_peak_mps=float(np.max(result.predicted[:, 3])),
            predicted_speed_mps=result.predicted[:, 3].tolist(),
            optimal_accel_horizon_mps2=result.controls[:, 0].tolist(),
            command_unclipped_mps=float(command), command_clipped_mps=self.mpc_speed_cmd,
            response_tau_s=float(cfg.speed_response_tau_s),
            response_compensated=bool(cfg.speed_response_tau_s > 0.),
            command_upper_mps=float(upper), lead_limit_mps=float(measured + lead), lead_mps=float(lead),
            jerk_limited=bool(accel < result.acceleration - 1e-6),
            lead_limited=bool(command > measured + lead + 1e-6),
            plan_limited=bool(command > float(np.max(result.predicted[:, 3])) + 1e-6))
        return self.mpc_speed_cmd

    # Step 53 (bag 18:47): at corner exit the plan plateaus at the speed cap and OSQP noise
    # makes it dip 0.002-0.03 m/s; the old 1e-3 per-step test then dropped the lead
    # 1.2 -> 0.5 for one tick = 0.7 m/s command drop (hesitation). Real braking inside the
    # horizon (>= 0.2 m/s in the bag) still counts as braking.
    ACCEL_LEAD_PLAN_DROP_TOL_MPS = 0.05
    # 0.05 m/s per tick at the original 50 Hz, expressed per second so changing
    # controller frequency does not change the physical acceleration ramp.
    ACCEL_LEAD_RAMP_MPS2 = 2.5

    @classmethod
    def _plan_never_brakes(cls, speeds):
        speeds = np.asarray(speeds, dtype=float)
        drop = np.maximum.accumulate(speeds) - speeds
        return float(np.max(drop)) <= cls.ACCEL_LEAD_PLAN_DROP_TOL_MPS

    # Behaviour/input STOPs keep the immediate 0 setpoint (state-machine semantics unchanged).
    # Step 49: trailing_without_target (TRAILING while the target list is momentarily empty,
    # 4x in the 16:14 run, 0.3-0.8 s each) uses the soft STOP ramp (max_decel, at most
    # mpc_fallback_max_s, then 0) instead of a one-tick 0 setpoint = VESC current braking.
    HARD_STOP_PREFIXES = ('unsupported_behavior', 'invalid_local_control_input')

    def _mpc_soft_stop(self, measured):
        status = str(getattr(self.mpc_result, 'status', ''))
        return (not status.startswith(self.HARD_STOP_PREFIXES) and self.mpc_stop_ticks <= self.mpc_fallback_max_ticks and self.mpc_speed_cmd is not None
                and self.mpc_speed_cmd > 0.0 and measured > self.STANDSTILL_NOISE_MPS)

    def _mpc_stop_steering(self, result, measured, rear, waypoints):
        """Steering while the MPC requests STOP (speed still ramps down unchanged).
        12-03 (bag 145528): holding and then recentering to 0 while still rolling at
        1-2.5 m/s in corner 2 (needed L*kappa -0.2..-0.3) drove the car 0.2-0.3 m further
        out every time. While moving on a valid pose, follow the local path with the
        rate-limited pure pursuit used by envelope recovery; at standstill or on a hard
        stop (input/behaviour failure) keep the previous hold/recenter behaviour."""
        status = str(getattr(result, 'status', ''))
        if measured > self.STANDSTILL_NOISE_MPS and not status.startswith(self.HARD_STOP_PREFIXES):
            try:
                steering = self._envelope_recovery_steering(rear, waypoints)
                if np.isfinite(steering):
                    return steering
            except (ValueError, IndexError, TypeError):
                pass
        if self._mpc_soft_stop(measured):
            return float(self.curr_steering_angle)  # hold during the soft-stop ramp (no corner jolt)
        return self._mpc_recenter_steering()

    def _mpc_recenter_steering(self):
        """Steering while the MPC requests STOP: move the last applied steering toward 0
        at the configured rate limit. Holding it forever (previous behaviour) kept the
        servo off-centre and fed the same stale steering back into every new solve."""
        cfg = self.lateral_mpc.config
        step = cfg.max_steer_rate * cfg.dt
        current = float(self.curr_steering_angle) if np.isfinite(self.curr_steering_angle) else 0.0
        current = float(np.clip(current, -cfg.max_steer, cfg.max_steer))
        return current - min(max(current, -step), step)

    def _mpc_trailing_cap(self, opponent, frenet, speed, track_length):
        """TRAILING speed cap for the MPC: the same trailing controller PP uses (gap PID to
        the target, static-obstacle standoff stop / crawl, blind-trailing floor), with the
        MPC max speed as the global speed. No target -> None: the caller requests STOP,
        as PP commands 0 when TRAILING has lost its target."""
        if opponent is None or frenet is None or not track_length:
            self.i_gap = 0
            return None
        self.opponent = opponent
        self.position_in_map_frenet = frenet
        self.speed_now = max(0.0, float(speed))
        self.track_length = track_length
        max_speed = self.lateral_mpc.config.max_speed
        cap = float(self.trailing_controller(max_speed))
        if not np.isfinite(cap):
            return 0.0
        if opponent[3] and not self.static_stop_latched and self.mpc_static_approach_decel_mps2 > 0.0:
            # Static target (step 36, lowspeed 20:44 bag): the PP rule above returns the
            # 0.2 m/s crawl as soon as the obstacle enters TRAILING, even 2.5 m away. As
            # a flat cap that is a 1.0 -> 0.2 step in one tick -> VESC current braking
            # (wheel speed to 0.06) every lap at s~1.1-1.9, while the avoidance path
            # arrives 1-45 ticks later. Only the standoff is a collision limit, so cap
            # by the speed from which the crawl is reachable at the standoff with a
            # moderate deceleration; the 0 latch at the standoff is unchanged.
            room = max(0.0, float(self.gap_actual) - self.static_min_standoff_m)
            envelope = np.sqrt(self.static_crawl_speed_mps ** 2
                               + 2.0 * self.mpc_static_approach_decel_mps2 * room)
            cap = max(cap, min(float(envelope), max_speed))
        return cap

    def integrated_loop(self, state, position, waypoints, speed, opponent=None, frenet=None, track_length=None):
        # Entire PP speed/steering preprocessing is bypassed. Unsupported behavior
        # states stop rather than silently losing opponent-following safeguards.
        # TRAILING: the MPC tracks the local path with every waypoint speed cap clipped
        # to the PP trailing-controller command (target gap / static standoff).
        self.mpc_speed_diagnostics = {}  # recovery must not publish the previous solve's fields
        measured = 0.0
        try:
            position = np.asarray(position, dtype=float)
            waypoints = np.asarray(waypoints, dtype=float)
            if position.shape != (1, 3):
                raise ValueError('invalid pose shape')
            measured = float(speed)
            if not np.isfinite(measured) or measured < -self.REVERSE_ODOM_TOL_MPS:
                raise ValueError('invalid_or_reverse_speed')
            measured = max(0.0, measured)  # clamp standstill jitter / post-braking odom undershoot
            rear = position[0].copy()
            if self.mpc_heading_robust:
                rear[2] = self.pose_prediction.condition_heading(rear)
            rear[:2] += self.pose_to_rear_axle_m * np.array([np.cos(rear[2]), np.sin(rear[2])])
            cfg = self.lateral_mpc.config
            if self.mpc_history_prediction:
                rear = self.pose_prediction.predict(rear, measured, cfg.wheelbase, self.mpc_latency_comp_s)
            else:
                for _ in range(int(round(self.mpc_latency_comp_s / cfg.dt))):
                    rear += cfg.dt * measured * np.array([np.cos(rear[2]), np.sin(rear[2]),
                                                          np.tan(self.curr_applied_steering)/cfg.wheelbase])
            if state == 'TRAILING':
                cap = self._mpc_trailing_cap(opponent, frenet, measured, track_length)
                self.mpc_trailing_cap = cap
                if cap is None:
                    result = self.lateral_mpc.reject('trailing_without_target', self.curr_steering_angle)
                else:
                    result = self.lateral_mpc.solve(np.r_[rear, measured], waypoints,
                                                    self.curr_steering_angle, safety_speed_cap=cap)
            else:
                self.mpc_trailing_cap = None
                self.i_gap = 0
                self.static_stop_latched = False
                if state not in ('GB_TRACK', 'START', 'OVERTAKE', 'RECOVERY'):
                    result = self.lateral_mpc.reject('unsupported_behavior:'+str(state), self.curr_steering_angle)
                else:
                    result = self.lateral_mpc.solve(np.r_[rear, measured], waypoints, self.curr_steering_angle)
        except (ValueError, IndexError, TypeError) as exc:
            # Reason kept in the status (e.g. invalid_or_reverse_speed) so the log
            # tells input loss from a reverse/odom-undershoot after hard braking.
            rear = np.zeros(3)
            result = self.lateral_mpc.reject('invalid_local_control_input:'+str(exc), self.curr_steering_angle)
        # Step 37: permanent-stop fix. outside_heading_envelope is re-checked on every tick
        # from the CURRENT pose, so once the car stops with |heading error| > the envelope
        # (5p0 bag 20:56, t=81.2 s, hairpin exit s~11.5) the MPC rejects forever and the
        # setpoint stays 0 until a human drives it. At low speed only, creep at
        # mpc_envelope_recovery_speed_mps with pure-pursuit steering toward the local path
        # until the MPC solves again. simple_mux estop/TTC and the not-engaged guard still
        # force 0 downstream; TRAILING and all other STOP reasons are unchanged.
        recovery = (not result.success and self.mpc_envelope_recovery_speed_mps > 0.0
                    and self.mpc_trailing_cap is None
                    and (str(result.status).endswith(':outside_heading_envelope')
                         # 12-03 (bag 145528, corner 2): the MEASURED pose is inside the
                         # envelope, only the return plan's prediction is not -> same creep.
                         or str(result.status).startswith('nonlinear_prediction_outside_envelope'))
                    and measured <= self.mpc_envelope_recovery_speed_mps + 0.1)
        if recovery:
            result = dataclasses.replace(result, status='envelope_recovery:' + str(result.status))
        self.mpc_result = result
        self._report_mpc_result()
        self.mpc_stop_ticks = 0 if result.success else self.mpc_stop_ticks + 1
        if recovery:
            steering = self._envelope_recovery_steering(rear, waypoints)
            self.record_applied_steering(steering, published=False)
            self.reset_mpc_speed_command()   # MPC restarts from the measured speed
            return (self.mpc_envelope_recovery_speed_mps, 0., 0., steering, rear[:2], 0., 0, 0.,
                    rear.reshape(1, 3))
        if result.success:
            steering = result.steering
        else:
            steering = self._mpc_stop_steering(result, measured, rear, waypoints)
        self.record_applied_steering(steering, published=False)
        speed_cmd = self._mpc_speed_command(result, measured)
        if self.mpc_trailing_cap is not None:
            speed_cmd = min(speed_cmd, self.mpc_trailing_cap)
            self.mpc_speed_cmd = speed_cmd
        self.mpc_speed_diagnostics.update(controller_speed_mps=float(speed_cmd),
                                         trailing_cap_mps=self.mpc_trailing_cap)
        point = result.reference[-1, :2] if result.success else rear[:2]
        nearest = int(np.argmin(np.linalg.norm(waypoints[:, :2]-rear[:2], axis=1))) if result.success else 0
        return (speed_cmd, result.acceleration, 0., steering,
                point, float(np.linalg.norm(point-rear[:2])), nearest, 0., rear.reshape(1, 3))

    def _envelope_recovery_steering(self, rear, waypoints, lookahead=1.0):
        """Pure pursuit (rear axle, fixed lookahead) toward the local path, rate-limited."""
        cfg = self.lateral_mpc.config
        xy = np.asarray(waypoints, dtype=float)[:, :2]
        i = int(np.argmin(np.linalg.norm(xy - rear[:2], axis=1)))
        arc = np.concatenate(([0.], np.cumsum(np.linalg.norm(np.diff(xy[i:], axis=0), axis=1))))
        dx, dy = xy[i + int(min(np.searchsorted(arc, lookahead), len(arc) - 1))] - rear[:2]
        lateral = -np.sin(rear[2]) * dx + np.cos(rear[2]) * dy
        target = np.arctan(2.0 * cfg.wheelbase * lateral / max(dx * dx + dy * dy, 1e-6))
        prev, step = float(self.curr_applied_steering), cfg.max_steer_rate * cfg.dt
        return float(np.clip(target, max(-cfg.max_steer, prev - step), min(cfg.max_steer, prev + step)))

    def _plan_lateral_accel_check(self, waypoints):
        """Physical lateral-acceleration limit applied to the PLAN, point by point:
        v_i <= sqrt(a_lat_max / |kappa_i|) with the planner's own kappa (column 5). The
        limit is the ggv ay_max the raceline was optimised with, so for a feasible plan
        this is a no-op (bit-identical waypoints); it only acts on a physically
        infeasible plan (e.g. sector scaling > 1, an avoidance spline). Returns the
        (possibly) clipped copy; self.mpc_lat_cap_active says whether it acted."""
        w = np.asarray(waypoints, dtype=float)
        kappa = np.abs(w[:, 5])
        with np.errstate(divide='ignore'):
            cap = np.where(kappa > 1e-6, np.sqrt(self.mpc_plan_lateral_accel_limit / np.maximum(kappa, 1e-12)), np.inf)
        over = w[:, 2] > cap + 0.01
        self.mpc_lat_cap_active = bool(np.any(over))
        if not self.mpc_lat_cap_active:
            return waypoints
        w = w.copy()
        w[over, 2] = cap[over]
        return w

    def main_loop(self, state, position_in_map, waypoint_array_in_map, speed_now, opponent, position_in_map_frenet, acc_now, track_length):
        return self.integrated_loop(state, position_in_map, waypoint_array_in_map, speed_now,
                                    opponent, position_in_map_frenet, track_length)

    def trailing_controller(self, global_speed):
        """
        Adjust the speed of the ego car to trail the opponent at a fixed distance
        Inputs:
            speed_command: velocity of global raceline
            self.opponent: frenet s position and vs velocity of opponent
            self.position_in_map_frenet: frenet s position and vs veloctz of ego car
        Returns:
            trailing_command: reference velocity for trailing
        """

        self.gap = (self.opponent[0] - self.position_in_map_frenet[0]) % self.track_length  # gap to opponent
        self.gap_actual = self.gap
        self.gap_should = self.trailing_vel_gain * self.speed_now + self.trailing_gap

        self.gap_error = self.gap_should - self.gap_actual
        self.v_diff = self.position_in_map_frenet[2] - self.opponent[2]
        self.i_gap = np.clip(self.i_gap + self.gap_error/self.loop_rate, -10, 10)

        p_value = self.gap_error * self.trailing_p_gain
        d_value = self.v_diff * self.trailing_d_gain
        i_value = self.i_gap * self.trailing_i_gain

        self.trailing_command = np.clip(self.opponent[2] - p_value - i_value - d_value, 0, global_speed)

        if self.opponent[3]:
            # Static obstacle. The gap to it does not change while we sit still, so the
            # previous behaviour -- stop at trailing_gap and release only once the gap grows
            # again -- could never release: whenever the avoidance planner failed to produce a
            # path, the car waited in front of the obstacle forever.
            #
            # Instead keep crawling towards it. Every centimetre changes the approach pose, so
            # the planner gets a fresh geometry to solve on each tick and usually finds a path
            # it could not find from further back. The only thing that stops the car is the
            # hard standoff distance, which is a collision limit rather than a trailing gap.
            stop_gap = self.static_min_standoff_m
            resume_gap = stop_gap + self.static_resume_hysteresis_m

            if self.gap_actual <= stop_gap:
                self.static_stop_latched = True
            elif self.static_stop_latched and self.gap_actual > resume_gap:
                # Hysteresis band, so centimetre-level Frenet noise cannot toggle the motor
                # between zero and a tiny positive command right at the standoff.
                self.static_stop_latched = False

            if self.static_stop_latched:
                # At the standoff there is nothing left to try that does not involve reversing.
                return 0.0

            if not self.opponent[4]:
                # Position is held from a stale detection: keep moving, but only at crawl speed.
                return self.static_crawl_speed_mps

            # Never settle at zero: the trailing PID wants to hold trailing_gap, which for a
            # static obstacle means standing still.
            return max(self.trailing_command, self.static_crawl_speed_mps)
        else:
            self.static_stop_latched = False

        if not self.opponent[3] and not self.opponent[4] and self.gap_actual > self.gap_should:
            self.trailing_command = max(self.blind_trailing_speed, self.trailing_command)

        return self.trailing_command

