#!/usr/bin/env python3
from math import exp

from opendbc.car import get_safety_config, get_friction, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarInterfaceBase, TorqueFromLateralAccelCallbackType, FRICTION_THRESHOLD, LatControlInputs
from opendbc.car.byd.values import CAR, CanBus, BydSafetyFlags, MPC_ACC_CAR, TORQUE_LAT_CAR, EXP_LONG_CAR, \
                                PLATFORM_HANTANG_DMEV, PLATFORM_TANG_DMI, PLATFORM_SONG_PLUS_DMI, PLATFORM_QIN_PLUS_DMI, PLATFORM_YUAN_PLUS_DMI_ATTO3
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.radar_interface import RadarInterface

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation

# ============================================================================
# 调参速查表（按优先级排序）
# ============================================================================
# 遇到的问题                          → 优先调整哪个参数  → 调整方向
# ---------------------------------------------------------------------------
# 入弯时车头往外推（转向不足）          → c（线性斜率）    → 增大（+0.003~0.005）
# 入弯时猛地往里扎（转向过度）          → c（线性斜率）    → 减小（-0.003~0.005）
# 弯道中段（弯心）被甩出去              → b（非线性幅值）  → 增大（+0.05~0.10）
# 弯道中段方向盘僵硬、回正晃动大        → b（非线性幅值）  → 减小（-0.05~0.10）
# 手感有阶梯感/突变感（不线性）         → a（缩放因子）    → 减小（-0.10~0.20）
# 直道中心区发虚、没安全感              → c（线性斜率）    → 轻微增大（+0.002）
# 直道频繁左右摆动（蛇行）              → c（线性斜率）    → 轻微减小（-0.002）
# 高速变道方向盘一把打过来（冲击感强）  → 此为MPC规划问题 → 改 lateral_planner.py，不动这里
# ============================================================================

# ============================================================
# 比亚迪唐 DMI 横向扭矩预设库（同一车型多风格）
# 使用方式：将下面 "ACTIVE_PRESET" 指向你想要的预设名称即可
# 公式：steer_torque = sig(lateral_accel * a) * b + lateral_accel * c
# ============================================================
# 1. 定义所有预设（每个参数的行末注释说明调大/调小分别解决什么问题）
BYD_TANG_DMI_PRESETS = {
    # ---------- 预设A：原厂均衡（默认基准）与汉DM保持一致 ----------
    # 特点：转向手感中性，入弯不紧不松，直道稳定性良好。
    # 适合：大多数日常路况，无需特别偏好。
    'stock': [
        1.807,   # a：调大→非线性介入早（中心区变沉），调小→过渡更平滑（消除阶梯感）
        1.674,   # b：调大→急弯最大力矩增加（抗推头），调小→弯道回正更稳（减少晃动）
        0.04,    # c：调大→入弯响应积极（治转向不足），调小→直道更安稳（治蛇行摆动）
    ],

    # ---------- 预设B：运动灵敏（解决入弯推头/转向不足） ----------
    # 特点：显著提升入弯第一把的响应速度，车头指向性极强。
    # 数值变化：c 提升 12.5%（0.04→0.045），b 小幅增加以支撑弯心。
    # 代价：高速直道会略微敏感，需要驾驶者更专注。
    # 适合：喜欢犀利劈弯、经常跑山路或高架匝道。
    'sport': [
        1.807,   # a：保持原厂，不改变介入时机
        1.72,    # b：↑ 调大 → 增加弯道中后段力道，解决弯心外抛（推头）
        0.045,   # c：↑ 调大 → 提升入弯灵敏度，解决第一把方向拉不进去
    ],

    # ---------- 预设C：极致舒适（专治乘客晕车/直道晃动） ----------
    # 特点：转向极其慵懒，所有动作都慢半拍，车身姿态极其平稳。
    # 数值变化：c 降低 12.5%（0.04→0.035），b 减少以削弱急弯冲击。
    # 代价：急弯（如掉头）需要提前打方向，否则容易推头冲出。
    # 适合：载家人出行、长途高速巡航。
    'comfort': [
        1.70,    # a：↓ 调小 → 拉长线性区，消除力矩突变，手感更自然
        1.60,    # b：↓ 调小 → 削弱急弯冲击力，减少乘客晃动感
        0.035,   # c：↓ 调小 → 降低入弯灵敏度，直道不再频繁修正
    ],

    # ---------- 预设D：线性自然（消除力矩断层感/阶梯感） ----------
    # 特点：大幅降低 a 值，让 S 型曲线介入极其平缓，手感随角度线性增加。
    # 数值变化：a 从 1.807 降至 1.65，几乎感觉不到非线性突变。
    # 代价：大角度急弯时手感偏轻，缺乏运动车的厚重阻尼。
    # 适合：觉得原厂方向盘“发贼”或“助力突变”的用户。
    'linear': [
        1.65,    # a：↓↓ 调小 → 彻底消除非线性突变，转向力矩线性递增
        1.65,    # b：小幅降低 → 急弯力道收敛，配合线性手感
        0.04,    # c：保持原厂 → 入弯响应不增不减，主要靠 a 改变手感
    ],

    'test': [
        1.65,    # a：↓↓ 调小 → 彻底消除非线性突变，转向力矩线性递增
        1.65,    # b：小幅降低 → 急弯力道收敛，配合线性手感
        0.038,    # c：保持原厂 → 入弯响应不增不减，主要靠 a 改变手感
    ],
}

# 2. 激活预设（切换时只改这一行，其他不动）
# 可选值: 'stock' | 'sport' | 'comfort' | 'linear'
ACTIVE_TANG_DMI_PRESET = 'test'   # <--- 在这里切换！改完后重启 OpenPilot 生效


NON_LINEAR_TORQUE_PARAMS = {
    # 汉系列（含原列表中的 YD_HAN_DM_20 和原有的 BYD_HAN_DM_20）
    CAR.BYD_HAN_DM_20: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DM_20: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_EV_20: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_DMI_25: [1.807, 1.674, 0.04],

    # 唐系列
    CAR.BYD_TANG_DM: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DMI_22: [1.807, 1.674, 0.04],

    # 23唐 DMI 使用上面激活的预设
    CAR.BYD_TANG_DMI_23: BYD_TANG_DMI_PRESETS[ACTIVE_TANG_DMI_PRESET],


    # CAR.BYD_TANG_DMI_23: [1.807, 1.674, 0.04],

    CAR.BYD_TANG_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DMI_25: [1.807, 1.674, 0.04],

    # 宋 PLUS 系列
    CAR.BYD_SONG_PLUS_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_25: [1.807, 1.674, 0.04],

    # 宋 PRO 系列
    CAR.BYD_SONG_PRO_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PRO_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PRO_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PRO_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PRO_DMI_25: [1.807, 1.674, 0.04],

    # 秦 PLUS 系列
    CAR.BYD_QIN_PLUS_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_QIN_PLUS_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_QIN_PLUS_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_QIN_PLUS_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_QIN_PLUS_DMI_25: [1.807, 1.674, 0.04],

    # 元 PLUS 系列
    CAR.BYD_YUAN_PLUS_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_YUAN_PLUS_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_YUAN_PLUS_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_YUAN_PLUS_DMI_24: [1.807, 1.674, 0.04],
    CAR.BYD_YUAN_PLUS_DMI_25: [1.807, 1.674, 0.04],
}

import os
BYD_RADAR = os.getenv("BYD_RADAR") is not None

class CarInterface(CarInterfaceBase):
    CarState = CarState
    CarController = CarController
    RadarInterface = RadarInterface

    def torque_from_lateral_accel_siglin(self, latcontrol_inputs: LatControlInputs, torque_params: structs.CarParams.LateralTorqueTuning,
                                    lateral_accel_error: float, lateral_accel_deadzone: float, friction_compensation: bool, gravity_adjusted: bool) -> float:
        friction = get_friction(lateral_accel_error, lateral_accel_deadzone, FRICTION_THRESHOLD, torque_params, friction_compensation)

        def sig(val):
            # https://timvieira.github.io/blog/post/2014/02/11/exp-normalize-trick
            if val >= 0:
                return 1 / (1 + exp(-val)) - 0.5
            else:
                z = exp(val)
                return z / (1 + z) - 0.5

        # The "lat_accel vs torque" relationship is assumed to be the sum of "sigmoid + linear" curves
        # An important thing to consider is that the slope at 0 should be > 0 (ideally >1)
        # This has big effect on the stability about 0 (noise when going straight)
        non_linear_torque_params = NON_LINEAR_TORQUE_PARAMS.get(self.CP.carFingerprint)
        assert non_linear_torque_params, "The params are not defined"
        a, b, c = non_linear_torque_params
        steer_torque = (sig(latcontrol_inputs.lateral_acceleration * a) * b) + (latcontrol_inputs.lateral_acceleration * c)
        return float(steer_torque) + friction

    def torque_from_lateral_accel(self) -> TorqueFromLateralAccelCallbackType:
        if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
            return self.torque_from_lateral_accel_siglin
        else:
            return self.torque_from_lateral_accel_linear

    @staticmethod
    def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, experimental_long, is_release, docs) -> structs.CarParams: # type: ignore
        ret.brand = "byd"
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]

        ret.dashcamOnly = False
        #disable simple pt radar due to mpc solver issue in official OP. It works with carrot/sunny/forg.
        if BYD_RADAR:
            ret.radarUnavailable = False
        else:
            ret.radarUnavailable = True #candidate not in PT_RADAR_CAR


        ret.minEnableSpeed = -1.
        ret.enableBsm = 0x418 in fingerprint[CanBus.ESC]
        ret.transmissionType = TransmissionType.direct

        ret.minEnableSpeed = -1.
        ret.minSteerSpeed = 0.1 * CV.KPH_TO_MS

        ret.steerActuatorDelay = 0.05
        ret.steerLimitTimer = 0.4

        if candidate in PLATFORM_HANTANG_DMEV:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.HAN_TANG_DMEV.value
        elif candidate in PLATFORM_TANG_DMI:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.TANG_DMI.value
        elif candidate in PLATFORM_SONG_PLUS_DMI:
                    ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.SONG_PLUS_DMI.value
        elif candidate in PLATFORM_QIN_PLUS_DMI:
                    ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.QIN_PLUS_DMI.value
        elif candidate in PLATFORM_YUAN_PLUS_DMI_ATTO3:
                    ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.YUAN_PLUS_DMI_ATTO3.value

        if candidate in MPC_ACC_CAR:
            ret.networkLocation = NetworkLocation.fwdCamera

        use_torque_lat = candidate in TORQUE_LAT_CAR

        if use_torque_lat:
            CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
        else:
            ret.lateralTuning.init('pid')
            ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[8.3 , 27.8], [8.3 , 27.8]]
            ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV   = [[0.6 ,  0.3], [0.2 ,  0.1]]
            ret.lateralTuning.pid.kf = 0.000072

        use_experimental_long = candidate in EXP_LONG_CAR

        ret.alphaLongitudinalAvailable = use_experimental_long
        ret.openpilotLongitudinalControl = experimental_long and ret.alphaLongitudinalAvailable

        ret.longitudinalTuning.kpBP, ret.longitudinalTuning.kiBP = [[0.],  [0.]]
        ret.longitudinalTuning.kpV,  ret.longitudinalTuning.kiV  = [[1.5], [0.3]]

        # model specific parameters
        # Todo: Developers please fill or add more models.
        supported_cars = (
            CAR.BYD_HAN_DM_20, CAR.BYD_HAN_EV_20, CAR.BYD_TANG_DM, CAR.BYD_SONG_PLUS_DMI_21, CAR.BYD_TANG_DMI_21, CAR.BYD_TANG_DMI_22, CAR.BYD_TANG_DMI_23, CAR.BYD_TANG_DMI_24, CAR.BYD_TANG_DMI_25, CAR.BYD_SONG_PLUS_DMI_22, CAR.BYD_SONG_PLUS_DMI_23, CAR.BYD_SONG_PLUS_DMI_24, CAR.BYD_SONG_PLUS_DMI_25, CAR.BYD_SONG_PRO_DMI_21, CAR.BYD_SONG_PRO_DMI_22, CAR.BYD_SONG_PRO_DMI_23, CAR.BYD_SONG_PRO_DMI_24, CAR.BYD_SONG_PRO_DMI_25, CAR.BYD_QIN_PLUS_DMI_21, CAR.BYD_QIN_PLUS_DMI_22, CAR.BYD_QIN_PLUS_DMI_23, CAR.BYD_QIN_PLUS_DMI_24, CAR.BYD_QIN_PLUS_DMI_25, CAR.BYD_YUAN_PLUS_DMI_21, CAR.BYD_YUAN_PLUS_DMI_22, CAR.BYD_YUAN_PLUS_DMI_23, CAR.BYD_YUAN_PLUS_DMI_24, CAR.BYD_YUAN_PLUS_DMI_25, CAR.BYD_HAN_DMI_21, CAR.BYD_HAN_DMI_22, CAR.BYD_HAN_DMI_23, CAR.BYD_HAN_DMI_24, CAR.BYD_HAN_DMI_25
        )
        if candidate in supported_cars:
            ret.minSteerSpeed = 0
            ret.autoResumeSng = True
            ret.startingState = True
            ret.startAccel = 0.8
            ret.stopAccel = -0.5
            ret.vEgoStarting = 0.2 * CV.KPH_TO_MS
            ret.vEgoStopping = 0.1 * CV.KPH_TO_MS
            ret.longitudinalActuatorDelay = 0.5
        else:
            ret.dashcamOnly = True

        return ret


# byd tuning suggestions
# torque mode (linear):
#   -Start with P = 1.0 and I = 0, FRICTION = 0, change the LAT_ACCEL_FACTOR until
#    vehicle can just about to go thought a medium curve at medium speed(say 50kph)
#   -Find a straight road and tune FRICTION until car stay in same position of lane,
#    don't worry if car hugs to left or right.
#   -I = 0.1 (default) then try. Keep tuning all values until you get a good enough
#    result. Commaai's PI loop have a funny anti-wind up method.
#   -Add the steering angle speed (angle slew rate) to stop the control loop from
#    tuning wheel too sharp.
