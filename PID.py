"""
VAV Fan Speed PID Controller (0–100 %)

Two-phase approach:
  1. on_begin_timestep_before_predictor:  acquire handles (data fully ready)
  2. on_end_of_system_timestep_before_hvac_reporting:  read → PID → write

Fixes vs. original:
  - Kp 50→15, Ki 10→1.5  (eliminate bang-bang saturation)
  - Added Kd derivative term for damping
  - Integral allowed negative (symmetric clamp) so controller can "unlearn"
  - Conditional-integration anti-windup (prevent, don't undo)
  - 0.3 °C deadband to stop hunting
  - Rate-of-change limit (max 20 % / timestep)

Writes 'Fan Air Mass Flow Rate' actuator on 'Var Spd Fan'.
Max flow = 3.6 kg/s  (3 m³/s × 1.2 kg/m³)
"""

from pyenergyplus.plugin import EnergyPlusPlugin


class FanSpeedPIDController(EnergyPlusPlugin):
# ligongguangbisd
    def __init__(self):
        super().__init__()
        self.handles_done = False

        # ── PID gains (tuned for 3-zone VAV office, Beijing) ──
        self.Kp = 15.0       # proportional  (% / °C)
        self.Ki = 1.5        # integral      (% / (°C·s))
        self.Kd = 4.0        # derivative    (% / (°C/s))

        self.speed_min = 0.0
        self.speed_max = 100.0
        self.max_mass_flow = 3.6            # kg/s

        self.T_set = 24.0                   # °C

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_speed = 50.0              # start at 50 %, smoother warmup

        # rate-of-change limit  (% / timestep)
        self.max_rate = 20.0                # = 120 %/min at 6 timesteps/hr

        # integral windup limits (symmetric)
        self.i_max = self.speed_max / max(self.Ki, 1e-6)   # ≈ 66.7
        self.i_min = -self.i_max

        # warmup state tracking
        self.was_warmup = False

        # handles (initialised to -1 = "not available")
        self.tz1 = -1
        self.tz2 = -1
        self.tz3 = -1
        self.oat = -1
        self.fan = -1

        self.use_zones = False

    # ── Phase 1: acquire handles early ──
    def on_begin_timestep_before_predictor(self, state) -> int:
        if self.handles_done:
            return 0
        if not self.api.exchange.api_data_fully_ready(state):
            return 0

        self.handles_done = True

        # zone temps
        self.tz1 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 101")
        self.tz2 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 102")
        self.tz3 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 103")

        # outdoor air (fallback)
        self.oat = self.api.exchange.get_variable_handle(
            state, "Site Outdoor Air Drybulb Temperature", "ENVIRONMENT")

        # fan actuator
        self.fan = self.api.exchange.get_actuator_handle(
            state, "Fan", "Fan Air Mass Flow Rate", "VAR SPD FAN")

        self.use_zones = (self.tz1 >= 0 and self.tz2 >= 0 and self.tz3 >= 0)

        if not self.use_zones and self.oat < 0:
            self.api.runtime.issue_severe(
                state, "PID: all handles invalid — cannot run")
            return 1
        if self.fan < 0:
            self.api.runtime.issue_severe(
                state, "PID: fan actuator handle invalid")
            return 1

        return 0

    # ── Phase 2: PID control ──
    def on_end_of_system_timestep_before_hvac_reporting(self, state) -> int:
        if not self.handles_done:
            return 0

        # ═══════════════════════════════════════════════════════════
        # WARMUP / SIZING PERIOD BYPASS
        # During warmup, EnergyPlus iterates the same day repeatedly
        # to find steady-state initial conditions.  Any control action
        # that changes step-to-step prevents convergence → use full flow.
        # ═══════════════════════════════════════════════════════════
        is_warmup = self.api.exchange.warmup_flag(state)

        if is_warmup:
            # Fixed full-speed during warmup: stable, repeatable,
            # lets EnergyPlus converge to a consistent initial state.
            mass_flow = self.max_mass_flow
            self.api.exchange.set_actuator_value(state, self.fan, mass_flow)
            # Record state for the transition out of warmup
            self.prev_speed = 100.0
            self.was_warmup = True
            return 0

        # --- transition out of warmup: reset integrator ---
        if self.was_warmup:
            self.integral = 0.0
            self.prev_error = 0.0
            self.prev_speed = 50.0
            self.was_warmup = False

        # --- compute error ---
        if self.use_zones:
            t_max = max(
                self.api.exchange.get_variable_value(state, self.tz1),
                self.api.exchange.get_variable_value(state, self.tz2),
                self.api.exchange.get_variable_value(state, self.tz3),
            )
            error = t_max - self.T_set
        else:
            oat_val = self.api.exchange.get_variable_value(state, self.oat)
            # hotter outdoors → more cooling needed
            error = max(0.0, (oat_val - 15.0) * 0.5)

        # --- deadband ---
        deadband = 0.3  # °C
        if abs(error) < deadband:
            error = 0.0

        dt = 1.0 / 6.0   # 10-min timestep

        # --- P term ---
        p_term = self.Kp * error

        # --- I term (conditional integration = proper anti-windup) ---
        # Only integrate when not saturated, OR when integration would pull
        # away from saturation
        sat_high = self.prev_speed >= self.speed_max
        sat_low  = self.prev_speed <= self.speed_min

        integrate = True
        if sat_high and error > 0:
            integrate = False      # already maxed, don't pile on
        if sat_low and error < 0:
            integrate = False      # already min, don't dig deeper

        if integrate:
            self.integral += error * dt
            # symmetric clamp
            self.integral = max(self.i_min, min(self.i_max, self.integral))

        i_term = self.Ki * self.integral

        # --- D term (on measurement, not error, to avoid derivative kick) ---
        # d(error)/dt = -d(measurement)/dt when setpoint is constant
        d_term = -self.Kd * (error - self.prev_error) / dt \
                 if dt > 0 else 0.0

        # --- total speed ---
        speed_raw = p_term + i_term + d_term
        speed = max(self.speed_min, min(self.speed_max, speed_raw))

        # --- rate-of-change limit ---
        delta = speed - self.prev_speed
        if delta > self.max_rate:
            speed = self.prev_speed + self.max_rate
        elif delta < -self.max_rate:
            speed = self.prev_speed - self.max_rate

        # --- write actuator ---
        mass_flow = (speed / 100.0) * self.max_mass_flow
        self.api.exchange.set_actuator_value(state, self.fan, mass_flow)

        # --- remember for next step ---
        self.prev_error = error
        self.prev_speed = speed

        return 0
