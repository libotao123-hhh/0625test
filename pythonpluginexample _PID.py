"""
EnergyPlus Python Plugin — 设备负荷分配（水温复位已由原生 SetpointManager:OutdoorAirReset 接管）

Python Plugin 负责:
  - 锅炉 dispatch 透传
  - 冷机均匀 PLR 分配
  - 冷却塔 dispatch 透传

水温 OAT 复位使用 EnergyPlus 原生 SetpointManager:OutdoorAirReset:
  - HW: OAT=-10→82°C, OAT=15→55°C
  - CHW: OAT=10→10°C, OAT=30→6.7°C
"""

from pyenergyplus.plugin import EnergyPlusPlugin


# ═══════════════════════════════════════════════════════════════════════
# 1. 锅炉负荷分配（简单透传）
# ═══════════════════════════════════════════════════════════════════════
class HeatingDispatchValues(EnergyPlusPlugin):
    """将热水回路的需求直接传递给锅炉"""

    def __init__(self):
        super().__init__()
        self.need_to_get_handles = True

    def on_user_defined_component_model(self, state) -> int:
        if self.api.exchange.api_data_fully_ready(state):
            if self.need_to_get_handles:
                self.heat_sys_1_loop_demand_handle = (
                    self.api.exchange.get_internal_variable_handle(
                        state,
                        "Supply Side Current Demand Rate",
                        "HeatSys1 Operation Scheme",
                    )
                )
                self.boiler_dispatch_handle = self.api.exchange.get_actuator_handle(
                    state,
                    "Plant Equipment Operation",
                    "Distributed Load Rate",
                    "HeatSys1 Operation Scheme:HeatSys1 Boiler",
                )
                self.need_to_get_handles = False

            demand = self.api.exchange.get_internal_variable_value(
                state, self.heat_sys_1_loop_demand_handle
            )
            if demand > 0.0:
                self.api.exchange.set_actuator_value(
                    state, self.boiler_dispatch_handle, demand
                )
            else:
                self.api.exchange.set_actuator_value(
                    state, self.boiler_dispatch_handle, 0.0
                )
            return 0
        return 0


# ═══════════════════════════════════════════════════════════════════════
# 2. 冷机负荷分配（按容量比例均匀分配）
# ═══════════════════════════════════════════════════════════════════════
class InitChillerCapacityAndCoolingDispatchValues(EnergyPlusPlugin):
    """按容量比例均匀分配冷机负荷"""

    def __init__(self):
        super().__init__()
        self.need_to_get_handles = True

    def on_user_defined_component_model(self, state) -> int:
        if self.api.exchange.api_data_fully_ready(state):
            if self.need_to_get_handles:
                self.total_chiller_capacity_handle = (
                    self.api.exchange.get_global_handle(state, "totChilCap")
                )
                self.chiller_1_capacity_handle = (
                    self.api.exchange.get_internal_variable_handle(
                        state, "Chiller Nominal Capacity", "CoolSys1 Chiller 1"
                    )
                )
                self.chiller_2_capacity_handle = (
                    self.api.exchange.get_internal_variable_handle(
                        state, "Chiller Nominal Capacity", "CoolSys1 Chiller 2"
                    )
                )
                self.cool_sys_1_loop_demand_handle = (
                    self.api.exchange.get_internal_variable_handle(
                        state,
                        "Supply Side Current Demand Rate",
                        "CoolSys1 Operation Scheme",
                    )
                )
                self.chiller_1_dispatch_handle = self.api.exchange.get_actuator_handle(
                    state,
                    "Plant Equipment Operation",
                    "Distributed Load Rate",
                    "CoolSys1 Operation Scheme:CoolSys1 Chiller 1",
                )
                self.chiller_2_dispatch_handle = self.api.exchange.get_actuator_handle(
                    state,
                    "Plant Equipment Operation",
                    "Distributed Load Rate",
                    "CoolSys1 Operation Scheme:CoolSys1 Chiller 2",
                )
                self.need_to_get_handles = False

            ch1_cap = self.api.exchange.get_internal_variable_value(
                state, self.chiller_1_capacity_handle
            )
            ch2_cap = self.api.exchange.get_internal_variable_value(
                state, self.chiller_2_capacity_handle
            )
            total_cap = ch1_cap + ch2_cap
            self.api.exchange.set_global_value(
                state, self.total_chiller_capacity_handle, total_cap
            )

            loop_demand = self.api.exchange.get_internal_variable_value(
                state, self.cool_sys_1_loop_demand_handle
            )
            if loop_demand < 0.0:
                uniform_plr = min(loop_demand / total_cap, 1.0)
                self.api.exchange.set_actuator_value(
                    state, self.chiller_1_dispatch_handle,
                    uniform_plr * ch1_cap,
                )
                self.api.exchange.set_actuator_value(
                    state, self.chiller_2_dispatch_handle,
                    uniform_plr * ch2_cap,
                )
            else:
                self.api.exchange.set_actuator_value(
                    state, self.chiller_1_dispatch_handle, 0.0
                )
                self.api.exchange.set_actuator_value(
                    state, self.chiller_2_dispatch_handle, 0.0
                )
            return 0
        return 0


# ═══════════════════════════════════════════════════════════════════════
# 3. 冷却塔负荷分配（透传）
# ═══════════════════════════════════════════════════════════════════════
class TowerDispatchValues(EnergyPlusPlugin):
    """将冷凝器回路需求直接传递给冷却塔"""

    def __init__(self):
        super().__init__()
        self.need_to_get_handles = True

    def on_user_defined_component_model(self, state) -> int:
        if self.api.exchange.api_data_fully_ready(state):
            if self.need_to_get_handles:
                self.tower_water_sys_loop_demand_handle = (
                    self.api.exchange.get_internal_variable_handle(
                        state,
                        "Supply Side Current Demand Rate",
                        "TowerWaterSys Operation Scheme",
                    )
                )
                self.tower_dispatch_handle = self.api.exchange.get_actuator_handle(
                    state,
                    "Plant Equipment Operation",
                    "Distributed Load Rate",
                    "TowerWaterSys Operation Scheme:TowerWaterSys CoolTower",
                )
                self.need_to_get_handles = False

            demand = self.api.exchange.get_internal_variable_value(
                state, self.tower_water_sys_loop_demand_handle
            )
            if demand < 0.0:
                self.api.exchange.set_actuator_value(
                    state, self.tower_dispatch_handle, demand
                )
            else:
                self.api.exchange.set_actuator_value(
                    state, self.tower_dispatch_handle, 0.0
                )
            return 0
        return 0
