"""
Adaptive MPC — Fan Speed Control
=================================
ARX(1) thermal model + RLS with forgetting factor + receding-horizon search.

Safety-first architecture:
  1. Feedforward minimum fan  = f(To)            — guarantees cooling in heat
  2. Deadband override:  Tz > T_set+1.5 → min 60 %  — emergency catch
  3. MPC optimisation over [floor .. 100 %]      — fine-tune above the floor

Model:  Tz[k+1] = θ₀·Tz[k] + θ₁·To[k] + θ₂·fan[k] + θ₃·Qsol[k] + θ₄
"""

from pyenergyplus.plugin import EnergyPlusPlugin


class AdaptiveMPC(EnergyPlusPlugin):

    T_set = 24.0
    T_max = 27.0
    T_min = 18.0

    N_pred = 4
    dt     = 600.0

    # ── feedforward floor  ──────────────────────────────────────────
    #   To ≤ 20 →  0 %   (no cooling needed)
    #   To = 30 → 30 %   (moderate)
    #   To ≥ 38 → 60 %   (severe heat)
    #   linear ramp between

    def _feedforward_floor(self, To):
        if To <= 20.0:
            return 0.0
        if To >= 38.0:
            return 60.0
        return (To - 20.0) * (60.0 / 18.0)   # 3.33 %/°C

    # ── MPC candidates:  full range, floor enforced at _write ──────
    fan_candidates = [0, 20, 40, 60, 80, 100]

    # ── cost weights ────────────────────────────────────────────────
    w_temp = 5.0            # comfort
    w_fan  = 0.5            # energy
    w_viol = 500.0          # hard-band violation

    # ── RLS ─────────────────────────────────────────────────────────
    lambda_rls = 0.95
    P0_diag    = 20.0
    n_param    = 5

    max_fan_mass_flow = 3.6

    # ── initial θ  ──────────────────────────────────────────────────
    def _init_theta(self):
        return [0.94,        # θ₀ — thermal inertia           [–]
                0.04,        # θ₁ — outdoor coupling          [–]
               -0.04,        # θ₂ — fan cooling               [°C / %]
                0.00005,     # θ₃ — solar gain                [°C / (W/m²)]
                1.5]         # θ₄ — bias                      [°C]

    def _clamp_theta(self):
        t = self.theta
        t[0] = max(0.75, min(0.995, t[0]))
        t[1] = max(-0.30, min(0.40,  t[1]))
        t[2] = max(-0.12, min(0.0,   t[2]))
        t[3] = max(-0.005, min(0.02,  t[3]))
        t[4] = max(-3.0,   min(8.0,   t[4]))

    # ═══════════════════════════════════════════════════════════════
    def __init__(self):
        super().__init__()
        self.handles_ok = False
        self.was_warmup = False

        self.theta = self._init_theta()
        self.P = [[self.P0_diag if i == j else 0.0
                   for j in range(self.n_param)]
                  for i in range(self.n_param)]

        self.phi_prev  = [24.0, 25.0, 100.0, 0.0, 1.0]
        self.fan_prev  = 100.0
        self.rls_count = 0

        self._tz1 = self._tz2 = self._tz3 = -1
        self._oat = self._sol = -1
        self._fan  = -1

    # ═══════════════════════════════════════════════════════════════
    #  Phase 1 — handles
    # ═══════════════════════════════════════════════════════════════
    def on_begin_timestep_before_predictor(self, state) -> int:
        if self.handles_ok:
            return 0
        if not self.api.exchange.api_data_fully_ready(state):
            return 0
        self.handles_ok = True

        self._tz1 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 101")
        self._tz2 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 102")
        self._tz3 = self.api.exchange.get_variable_handle(
            state, "Zone Mean Air Temperature", "THERMAL ZONE: SPACE 103")
        self._oat = self.api.exchange.get_variable_handle(
            state, "Site Outdoor Air Drybulb Temperature", "ENVIRONMENT")
        self._sol = self.api.exchange.get_variable_handle(
            state, "Site Direct Solar Radiation Rate per Area", "ENVIRONMENT")
        self._fan = self.api.exchange.get_actuator_handle(
            state, "Fan", "Fan Air Mass Flow Rate", "VAR SPD FAN")

        ok_zone = (self._tz1 >= 0 and self._tz2 >= 0 and self._tz3 >= 0)
        if not ok_zone and self._oat < 0:
            self.api.runtime.issue_severe(state, "MPC: no temperature source")
            return 1
        if self._fan < 0:
            self.api.runtime.issue_severe(state, "MPC: fan actuator not found")
            return 1
        return 0

    # ═══════════════════════════════════════════════════════════════
    #  Phase 2 — control
    # ═══════════════════════════════════════════════════════════════
    def on_end_of_system_timestep_before_hvac_reporting(self, state) -> int:
        if not self.handles_ok:
            return 0

        # warmup
        if self.api.exchange.warmup_flag(state):
            self._write_fan(state, 100.0)
            self.was_warmup = True
            return 0
        if self.was_warmup:
            self._reset()
            self.was_warmup = False
            self._write_fan(state, 80.0)
            return 0

        # read
        Tz, To, Qsol = self._read(state)

        # RLS
        self._rls(Tz)

        # ── compute control floor ─────────────────────────────────
        floor = self._feedforward_floor(To)           # weather floor
        if Tz > self.T_set + 1.5:                     # emergency catch
            floor = max(floor, 60.0)
        elif Tz > self.T_set + 1.0:
            floor = max(floor, 40.0)

        # MPC search over remaining range
        fan_mpc = self._search(Tz, To, Qsol)
        fan_out = max(floor, fan_mpc)                 # apply floor
        fan_out = min(100.0, fan_out)

        # rate limit
        delta = fan_out - self.fan_prev
        if delta > 35.0:
            fan_out = self.fan_prev + 35.0
        elif delta < -30.0:
            fan_out = self.fan_prev - 30.0

        self._write_fan(state, fan_out)

        self.phi_prev = [Tz, To, fan_out, Qsol, 1.0]
        self.fan_prev = fan_out
        return 0

    # ═══════════════════════════════════════════════════════════════
    #  helpers
    # ═══════════════════════════════════════════════════════════════

    def _read(self, state):
        if self._tz1 >= 0:
            Tz = max(self.api.exchange.get_variable_value(state, self._tz1),
                     self.api.exchange.get_variable_value(state, self._tz2),
                     self.api.exchange.get_variable_value(state, self._tz3))
        else:
            Tz = self.api.exchange.get_variable_value(state, self._oat)
        To = (self.api.exchange.get_variable_value(state, self._oat)
              if self._oat >= 0 else 20.0)
        Qs = (self.api.exchange.get_variable_value(state, self._sol)
              if self._sol >= 0 else 0.0)
        return Tz, To, Qs

    def _write_fan(self, state, pct):
        pct = max(0.0, min(100.0, pct))
        self.api.exchange.set_actuator_value(
            state, self._fan, (pct / 100.0) * self.max_fan_mass_flow)

    def _reset(self):
        self.theta = self._init_theta()
        self.P = [[self.P0_diag if i == j else 0.0
                   for j in range(self.n_param)]
                  for i in range(self.n_param)]
        self.phi_prev  = [24.0, 25.0, 80.0, 0.0, 1.0]
        self.fan_prev  = 80.0
        self.rls_count = 0

    def _predict(self, Tz, To, fan, Qsol):
        phi = [Tz, To, fan, Qsol, 1.0]
        s = 0.0
        for i in range(self.n_param):
            s += self.theta[i] * phi[i]
        return s

    # ── MPC search ──────────────────────────────────────────────────

    def _search(self, Tz0, To0, Qsol0):
        best_cost = 1e30
        best_fan  = self.fan_prev

        for fi in range(len(self.fan_candidates)):
            fan1 = float(self.fan_candidates[fi])
            cost = 0.0
            Tz   = Tz0
            fan_k = fan1

            for step in range(self.N_pred):
                Tz_next = self._predict(Tz, To0, fan_k, Qsol0)
                cost   += self._cost(Tz_next, fan_k)
                Tz      = Tz_next

                if step < self.N_pred - 1:
                    err = Tz - self.T_set
                    fan_k = max(0.0, min(100.0, fan_k + err * 25.0))

            if cost < best_cost:
                best_cost = cost
                best_fan  = fan1

        return best_fan

    def _cost(self, Tz, fan_pct):
        c = self.w_temp * (Tz - self.T_set) ** 2
        c += self.w_fan * (fan_pct / 100.0) ** 2
        if Tz > self.T_max:
            c += self.w_viol * (Tz - self.T_max) ** 2
        if Tz < self.T_min:
            c += self.w_viol * (self.T_min - Tz) ** 2
        return c

    # ── RLS update ──────────────────────────────────────────────────

    def _rls(self, Tz_meas):
        phi = self.phi_prev
        y   = Tz_meas

        P_phi = [0.0] * self.n_param
        for i in range(self.n_param):
            s = 0.0
            for j in range(self.n_param):
                s += self.P[i][j] * phi[j]
            P_phi[i] = s

        denom = self.lambda_rls
        for i in range(self.n_param):
            denom += phi[i] * P_phi[i]
        if abs(denom) < 1e-12:
            return

        K = [v / denom for v in P_phi]

        y_pred = 0.0
        for i in range(self.n_param):
            y_pred += self.theta[i] * phi[i]
        e = y - y_pred

        for i in range(self.n_param):
            self.theta[i] += K[i] * e

        phiT_P = [0.0] * self.n_param
        for i in range(self.n_param):
            s = 0.0
            for j in range(self.n_param):
                s += phi[j] * self.P[j][i]
            phiT_P[i] = s

        for i in range(self.n_param):
            for j in range(self.n_param):
                self.P[i][j] = (self.P[i][j] - K[i] * phiT_P[j]) / self.lambda_rls

        self.rls_count += 1
        self._clamp_theta()
