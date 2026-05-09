#include "AngleSolver.h"

#include <math.h>
#include <string.h>

#include "pid.h"
#include "TaskSharedData.h"
#include "CalibrationTask.h"

// AngleSolver 模块职责：
// 1) 汇总舵机反馈与编码器反馈，完成关节闭环输入构建；
// 2) 执行目标限幅、双环 PID 解算与两种控制模式下发；
// 3) 处理单关节急停、joint16 双反馈故障与反绕保护状态机。

#ifndef SOLVER_DIAG_LOG_ENABLE
#define SOLVER_DIAG_LOG_ENABLE 0
#endif

// Reverse/tendon/boundary guards depend on the calibrated boot-tighten zero.
// Keep them disabled by default while boot-tighten calibration is being validated.
#ifndef REVERSE_GUARD_ENABLE
#define REVERSE_GUARD_ENABLE 0
#endif

// 由 SystemTask 初始化的全局对象与映射表。
extern ServoBusManager servoBus0;
extern ServoBusManager servoBus1;
extern ServoBusManager servoBus2;
extern ServoBusManager servoBus3;
extern AngleSolver angleSolver;
extern JointMapItem jointMap[ENCODER_TOTAL_NUM];
extern MotorMapItem joint16SecondaryMotor;
extern MotorMapItem motorMap[SERVO_TOTAL_NUM];

// 构造函数：清零缓存，等待 init()/setPIDParams() 配置。
AngleSolver::AngleSolver() : _initialized(false)
{
    memset(_zeroOffsets, 0, sizeof(_zeroOffsets));
    memset(_gearRatios, 0, sizeof(_gearRatios));
    memset(_directions, 0, sizeof(_directions));
    memset(_pids, 0, sizeof(_pids));
}

// 初始化解算器基础参数（零偏、传动比、方向）。
void AngleSolver::init(int16_t* zeroOffsets, float* gearRatios, int8_t* directions)
{
    for (int i = 0; i < JOINT_COUNT; i++)
    {
        _zeroOffsets[i] = zeroOffsets[i];
        _gearRatios[i] = gearRatios[i];
        _directions[i] = directions[i];
    }
    _initialized = true;
}

// 设置双环 PID 参数：
// pidParams[0] 为外环（角度环），pidParams[1] 为内环（位置环）。
void AngleSolver::setPIDParams(float pidParams[][PID_PARAMETER_NUM])
{
    for (int i = 0; i < JOINT_COUNT; i++)
    {
        PID_Init(&_pids[i][0], PID_POSITION, pidParams[0]);
        PID_Init(&_pids[i][1], PID_POSITION, pidParams[1]);
    }
}

// 双环解算：
// 1) 外环根据目标角与编码器角度得到位置增量；
// 2) 内环根据目标位置与绝对位置输出舵机目标脉冲。
bool AngleSolver::compute(float* targetDegs, float* magActualDegs,
                          const int32_t* absolutePosition, int16_t* outServoPulses)
{
    for (int i = 0; i < JOINT_COUNT; i++)
    {
        f_PID_Calculate(&_pids[i][0], targetDegs[i], magActualDegs[i]);

        const float loop2Target = _pids[i][0].Output + (float)absolutePosition[i];
        const float loop2Actual = (float)absolutePosition[i];
        f_PID_Calculate(&_pids[i][1], loop2Target, loop2Actual);

        outServoPulses[i] = (int16_t)_pids[i][1].Output + absolutePosition[i];
    }
    return true;
}

// 读取指定关节某一环路的 PID 输出（用于调试上报）。
float AngleSolver::getPidOutput(uint8_t jointIndex, uint8_t loopIndex) const
{
    if (jointIndex >= JOINT_COUNT || loopIndex > 1) {
        return 0.0f;
    }
    return _pids[jointIndex][loopIndex].Output;
}

// 编码器基础常量（14bit，16384counts/圈）。
static const int32_t kEncoderModulo = 16384;
static const int32_t kEncoderHalfTurn = kEncoderModulo / 2;
// 映射时的边界裕量，减少边界跳变导致的误判。
static const int32_t kEncoderMarginCounts = (kEncoderModulo * 10 + 180) / 360;

// 调试包关注的关节索引列表（仅影响调试输出）。
// 当前 PID 调参上位机默认针对 bus1 / ID9~12，也就是 J08~J11。
static const uint8_t kDebugJointIndices[] = {
    0, 1, 2, 3, 4, 5, 6,
    7, 8, 9, 10, 11, 12, 13,
    14, 15, 16, 17, 18, 19, 20
};
static const uint8_t kDebugJointCount =
    (uint8_t)(sizeof(kDebugJointIndices) / sizeof(kDebugJointIndices[0]));

// joint16 双舵机拮抗参数：
// - 副反馈投影到主坐标: S_proj = -S + secondaryOffset
// - 副舵机目标:          T_sub  = -T_main + secondaryOffset + tensionBias
// - 一致性判故障: abs(P - S_proj) > threshold 持续 faultCycles 周期
static const uint8_t kJoint16Index = 16;
static const int32_t kJoint16SecondaryOffset = 0;
static const int32_t kJoint16TensionBias = 0;
static const int32_t kJoint16DiffThresholdCounts = 180;
static const uint8_t kJoint16DiffFaultCycles = 3;

static const uint32_t kCanBusOfflineTimeoutMs = 300;
static const uint16_t kEncoderDisconnectRaw = 0xFFFF;
static const int16_t kOverloadLoadHigh = 235;
static const uint8_t kOverloadHighCycles = 3;

// 放绳反绕保护阈值（平衡档）。
static const float kReleaseWindowEnterTargetDeltaDeg = -0.3f;
static const float kReleaseWindowExitTargetDeltaDeg = 0.3f;
static const float kReleaseFilterAlpha = 0.25f;
static const float kReleaseActualDeadbandDeg = 0.2f;
static const int32_t kReleaseAccumPrecheckCounts = 256;
static const int32_t kReleaseAccumEarlyFaultCounts = 512;
static const int32_t kReleaseAccumHalfTurnCounts = 2048;
static const int32_t kReleaseAccumFullTurnCounts = 4096;
static const float kReleaseForwardDeltaDeg = 2.0f;
static const float kReleaseMinReturnAccumDeg = 1.5f;
static const uint8_t kReleaseForwardAnomalyCycles = 3;
static const float kReleaseRecoverPullCmdDeg = 2.5f;
static const float kReleaseRecoverTrackErrDeg = 1.5f;
static const uint8_t kReleaseRecoverStableCycles = 8;
static const int32_t kTendonGuardReleaseMarginCounts = 0;
static const float kTendonGuardReleaseAngleEpsDeg = 0.0f;
static const int32_t kDirectReleaseCommandDeltaCounts = 1;

typedef struct
{
    uint8_t initialized;
    uint8_t faultActive;
    uint8_t catastrophicFault;
    uint8_t releaseWindowActive;
    int32_t releaseServoAccumCounts;
    float actualReturnAccumDeg;
    float filteredActualDeg;
    uint8_t forwardAnomalyCycles;
    uint8_t recoverStableCycles;
    float prevTargetDeg;
    float prevActualDeg;
    int32_t prevServoPos;
} ReleaseGuardState;

// 协议映射值限幅，避开断连保留值范围。

static int16_t clampMappedCountForProtocol(int32_t value)
{
    if (value > 32766) return 32766;
    if (value < -32768) return -32768;
    return (int16_t)value;
}

static int16_t servoLoadMagnitude(int16_t rawLoad)
{
    int16_t mag = rawLoad;
    if (mag < 0) {
        mag = -mag;
    }
    return (int16_t)(mag & 0x03FF);
}

static int16_t clampServoPos(int32_t value)
{
    if (value > 30719) return 30719;
    if (value < -30719) return -30719;
    return (int16_t)value;
}

static bool isServoAbsSaturated(int32_t value)
{
    return (value >= 30000) || (value <= -30000);
}

static int16_t clampServoSingleTurnRaw(int32_t value)
{
    if (value > 4095) return 4095;
    if (value < 0) return 0;
    return (int16_t)value;
}

static int16_t expandSingleTurnTargetNearCurrent(int32_t currentAbsPos, int16_t singleTurnRaw)
{
    const int32_t baseTarget = (int32_t)clampServoSingleTurnRaw(singleTurnRaw);
    int32_t bestTarget = baseTarget;
    int32_t bestDistance = 0x7FFFFFFF;

    // 在当前圈及相邻两圈中寻找与当前多圈位置最近的等效目标。
    const int32_t currentTurn = currentAbsPos / 4096;
    for (int32_t turnOffset = -1; turnOffset <= 1; ++turnOffset)
    {
        const int32_t candidate = baseTarget + (currentTurn + turnOffset) * 4096;
        const int32_t distance = (candidate >= currentAbsPos)
            ? (candidate - currentAbsPos)
            : (currentAbsPos - candidate);
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestTarget = candidate;
        }
    }

    return clampServoPos(bestTarget);
}

static int32_t anchorSingleTurnSweepToCurrent(int32_t currentAbsPos, int16_t singleTurnRaw)
{
    return (int32_t)expandSingleTurnTargetNearCurrent(currentAbsPos, singleTurnRaw);
}

// 按安装方向统一编码器方向，输出范围 [0, kEncoderModulo)。
static int32_t orientEncoderRaw(uint16_t rawValue, int8_t direction)
{
    int32_t oriented = (int32_t)rawValue & (kEncoderModulo - 1);
    if (direction < 0) {
        oriented = (kEncoderModulo - oriented) & (kEncoderModulo - 1);
    }
    return oriented;
}

// 增量折叠到半圈范围，得到最短路径差值。
static int32_t wrapEncoderDelta(int32_t delta)
{
    while (delta > kEncoderHalfTurn) delta -= kEncoderModulo;
    while (delta < -kEncoderHalfTurn) delta += kEncoderModulo;
    return delta;
}

// 舵机单圈 raw [0,4095] 对应周期 4096；sweep 差分按最短弧折叠，避免 0/4095 边界出现 ±4095 大跳。
static const int32_t kServoSingleTurnModulo = 4096;
static const int32_t kServoSingleTurnHalf = kServoSingleTurnModulo / 2;

static int32_t wrapServoRawDelta(int32_t delta)
{
    while (delta > kServoSingleTurnHalf) delta -= kServoSingleTurnModulo;
    while (delta < -kServoSingleTurnHalf) delta += kServoSingleTurnModulo;
    return delta;
}

// 优先使用自动标定零偏，失败时回退到手动零偏表。
static int32_t getEncoderOffset(uint8_t jointIndex)
{
    if (jointIndex >= ENCODER_TOTAL_NUM) return 0;
    if (g_jointCalibResult[jointIndex].success) {
        return g_jointCalibResult[jointIndex].offset;
    }
    return g_encoderOffsetManual[jointIndex];
}

// 编码器计数 -> 角度（度）。
static float convertEncoderCountToDeg(int32_t encoderCount)
{
    return (float)encoderCount * 360.0f / (float)kEncoderModulo;
}

// 目标角限幅：
// - 标定后 0deg 为放松端，负目标角没有物理意义，统一钳到 0；
// - 保留上限保护，避免超过标定可用角范围。
static float clampJointTargetDegByCalib(float targetDeg, uint8_t jointIndex)
{
    if (!isfinite(targetDeg)) {
        targetDeg = 0.0f;
    }
    if (jointIndex >= ENCODER_TOTAL_NUM) {
        return 0.0f;
    }

    const int32_t maxCount =
        g_jointCalibConfig[jointIndex].angleScope -
        g_jointCalibConfig[jointIndex].bottomReserved -
        g_jointCalibConfig[jointIndex].topReserved;
    const float maxDeg = convertEncoderCountToDeg(maxCount);

    if (!isfinite(maxDeg) || maxDeg <= 0.0f) {
        return 0.0f;
    }
    if (targetDeg < 0.0f) {
        return 0.0f;
    }
    if (targetDeg > maxDeg) {
        return maxDeg;
    }
    return targetDeg;
}

// 单关节急停判定：任一输入状态异常即触发急停。
static bool shouldEmergencyStop(bool canBusOnline,
                                const RemoteSensorData_t& sensorData,
                                const MappedAngleData_t& mappedData,
                                uint8_t jointIndex)
{
    if (!canBusOnline || !sensorData.isValid) {
        return true;
    }
    if (jointIndex >= ENCODER_TOTAL_NUM) {
        return true;
    }
    if (sensorData.errorFlags[jointIndex] != 0) {
        return true;
    }
    if (mappedData.validFlags[jointIndex] == 0) {
        return true;
    }
    return false;
}

// 总线索引 -> 总线管理器实例。
static ServoBusManager* getBusByIndex(uint8_t busIndex)
{
    switch (busIndex)
    {
    case 0: return &servoBus0;
    case 1: return &servoBus1;
    case 2: return &servoBus2;
    case 3: return &servoBus3;
    default: return NULL;
    }
}

// 通过 bus + servoId 找到电机通道索引，找不到返回 -1。
static int findMotorChannel(uint8_t bus, uint8_t id)
{
    for (int i = 0; i < SERVO_TOTAL_NUM; i++)
    {
        if (motorMap[i].busIndex == bus && motorMap[i].servoID == id) {
            return i;
        }
    }
    return -1;
}

// 向某总线读取列表追加目标舵机（自动去重）。
static bool addReadTarget(uint8_t busIds[NUM_BUSES][MAX_SERVOS_PER_BUS],
                          uint8_t busCounts[NUM_BUSES],
                          uint8_t bus,
                          uint8_t id)
{
    if (bus >= NUM_BUSES) {
        return false;
    }
    for (uint8_t i = 0; i < busCounts[bus]; i++)
    {
        if (busIds[bus][i] == id) {
            return true;
        }
    }
    if (busCounts[bus] >= MAX_SERVOS_PER_BUS) {
        return false;
    }
    busIds[bus][busCounts[bus]++] = id;
    return true;
}

static void clearReleaseWindowTracking(ReleaseGuardState* guard)
{
    if (!guard) {
        return;
    }
    guard->releaseWindowActive = 0;
    guard->releaseServoAccumCounts = 0;
    guard->actualReturnAccumDeg = 0.0f;
    guard->forwardAnomalyCycles = 0;
}

static void resetReleaseGuardState(ReleaseGuardState* guard)
{
    if (!guard) {
        return;
    }
    memset(guard, 0, sizeof(*guard));
}

static void resetAllReleaseGuardStates(ReleaseGuardState guards[ENCODER_TOTAL_NUM])
{
    for (uint8_t i = 0; i < ENCODER_TOTAL_NUM; i++)
    {
        resetReleaseGuardState(&guards[i]);
    }
}

static bool updateReleaseGuardState(ReleaseGuardState* guard,
                                    float targetDeg,
                                    float actualDeg,
                                    int32_t servoPos,
                                    bool inputsValid)
{
    // 反绕/异常释放保护状态机。
    //
    // 参数含义：
    // - guard:      当前关节对应的保护状态缓存，记录上一次目标/反馈/舵机位置等信息
    // - targetDeg:  当前周期的目标关节角（上层希望关节去到哪里）
    // - actualDeg:  当前周期的实际关节角（来自磁编码器）
    // - servoPos:   当前周期的舵机绝对位置/累计位置（用于判断舵机是否持续在卷/放）
    // - inputsValid:本周期输入是否可信；若编码器/舵机反馈异常，则先暂停保护判断
    //
    // 返回值：
    // - true:  当前处于反绕/异常释放故障
    // - false: 当前未触发故障
    if (!guard) {
        return false;
    }

    // 避免 NaN/Inf 污染状态机，异常浮点一律按 0 处理。
    if (!isfinite(targetDeg)) {
        targetDeg = 0.0f;
    }
    if (!isfinite(actualDeg)) {
        actualDeg = 0.0f;
    }

    if (!guard->initialized)
    {
        // 首次进入时只建立基线，不做故障判定。
        // 后续周期都将基于“与上次相比变化了多少”来判断是否异常。
        guard->initialized = 1;
        guard->filteredActualDeg = actualDeg;
        guard->prevActualDeg = actualDeg;
        guard->prevTargetDeg = targetDeg;
        guard->prevServoPos = servoPos;
        return guard->faultActive != 0;
    }

    // targetDelta:
    //   本周期目标角相对上周期的变化量。
    //   若显著减小，通常表示“释放/放绳”方向命令开始出现。
    const float targetDelta = targetDeg - guard->prevTargetDeg;

    // actualDeg 来自磁编码器，可能有抖动；先做一阶低通滤波再参与保护判断。
    guard->filteredActualDeg =
        kReleaseFilterAlpha * actualDeg + (1.0f - kReleaseFilterAlpha) * guard->filteredActualDeg;

    // actualDelta:
    //   本周期实际关节角变化量。
    //   < 0 说明关节朝“回退/释放”方向移动；
    //   > 0 说明关节还在朝“正向拉紧”方向移动。
    float actualDelta = guard->filteredActualDeg - guard->prevActualDeg;
    if (fabsf(actualDelta) < kReleaseActualDeadbandDeg) {
        actualDelta = 0.0f;
    }

    // servoDelta:
    //   舵机位置变化量的绝对值，只关心“舵机是否明显动了”，不关心正负号。
    //   因为这里的目标是识别：舵机已经持续运动，但关节没有按预期释放。
    int32_t servoDelta = servoPos - guard->prevServoPos;
    if (servoDelta < 0) {
        servoDelta = -servoDelta;
    }

    if (!inputsValid)
    {
        // 反馈不可信时，不继续积累本轮保护窗口，避免坏数据误判。
        // 但不强行清 faultActive，让上层决定是否复位。
        clearReleaseWindowTracking(guard);
        guard->recoverStableCycles = 0;
        guard->initialized = 0;
        guard->prevTargetDeg = targetDeg;
        guard->prevActualDeg = guard->filteredActualDeg;
        guard->prevServoPos = servoPos;
        return guard->faultActive != 0;
    }

    // 进入 release window:
    //   目标角开始明显减小，说明上层正在做释放/放绳动作。
    if (targetDelta <= kReleaseWindowEnterTargetDeltaDeg) {
        guard->releaseWindowActive = 1;
    }
    // 退出 release window:
    //   目标角重新增大，说明又开始拉回/收紧，可以结束本轮释放检测。
    if (targetDelta >= kReleaseWindowExitTargetDeltaDeg) {
        clearReleaseWindowTracking(guard);
    }

    if (guard->releaseWindowActive)
    {
        // 只要处于 release window，就累计“舵机一共走了多少”。
        if (servoDelta > 0) {
            const int32_t remaining = 0x7FFFFFFF - guard->releaseServoAccumCounts;
            guard->releaseServoAccumCounts += (servoDelta > remaining) ? remaining : servoDelta;
        }

        // 只累计关节“朝释放方向”真正回退了多少角度。
        if (actualDelta < 0.0f) {
            guard->actualReturnAccumDeg += -actualDelta;
        }

        // 如果舵机已经明显在释放，但关节反而继续往正向走，
        // 说明有异常趋势（例如反绕、卡滞、绳路不对）。
        if ((guard->releaseServoAccumCounts >= kReleaseAccumPrecheckCounts) &&
            (actualDelta >= kReleaseForwardDeltaDeg))
        {
            if (guard->forwardAnomalyCycles < 255) {
                guard->forwardAnomalyCycles++;
            }
        }
        else
        {
            guard->forwardAnomalyCycles = 0;
        }

        // 以下是几个故障触发条件，严重程度从高到低可以这样理解：
        // 1) 舵机释放累计过大（整圈级别） -> 灾难性故障
        // 2) 舵机释放累计很大（半圈级别） -> 明显异常
        // 3) 舵机已经释放不少，但关节几乎没回退 -> 疑似空绕/松脱
        // 4) 舵机释放时，关节连续多周期朝错误方向运动 -> 疑似反绕/受阻
        if (guard->releaseServoAccumCounts >= kReleaseAccumFullTurnCounts) {
            guard->faultActive = 1;
            guard->catastrophicFault = 1;
        } else if (guard->releaseServoAccumCounts >= kReleaseAccumHalfTurnCounts) {
            guard->faultActive = 1;
        } else if ((guard->releaseServoAccumCounts >= kReleaseAccumEarlyFaultCounts) &&
                   (guard->actualReturnAccumDeg <= kReleaseMinReturnAccumDeg)) {
            guard->faultActive = 1;
        } else if ((guard->releaseServoAccumCounts >= kReleaseAccumPrecheckCounts) &&
                   (guard->forwardAnomalyCycles >= kReleaseForwardAnomalyCycles)) {
            guard->faultActive = 1;
        }
    }
    else
    {
        // 不在释放窗口时，清空本轮释放检测的累计量，但不主动清 faultActive。
        guard->releaseServoAccumCounts = 0;
        guard->actualReturnAccumDeg = 0.0f;
        guard->forwardAnomalyCycles = 0;
    }

    if (guard->faultActive && !guard->catastrophicFault)
    {
        // 非灾难性故障允许自动恢复：
        // - 若上层重新发出“拉回/收紧”方向命令，可直接尝试解锁
        // - 或者实际角重新稳定跟踪目标若干周期后自动清故障
        bool clearFault = false;
        if (targetDelta >= kReleaseRecoverPullCmdDeg) {
            clearFault = true;
        } else {
            const float trackErr = fabsf(targetDeg - guard->filteredActualDeg);
            if (trackErr <= kReleaseRecoverTrackErrDeg) {
                if (guard->recoverStableCycles < 255) {
                    guard->recoverStableCycles++;
                }
            } else {
                guard->recoverStableCycles = 0;
            }
            if (guard->recoverStableCycles >= kReleaseRecoverStableCycles) {
                clearFault = true;
            }
        }

        if (clearFault)
        {
            // 清故障时同步清空本轮释放窗口内的累计状态，避免旧状态残留。
            guard->faultActive = 0;
            guard->releaseWindowActive = 0;
            guard->releaseServoAccumCounts = 0;
            guard->actualReturnAccumDeg = 0.0f;
            guard->forwardAnomalyCycles = 0;
            guard->recoverStableCycles = 0;
        }
    }

    // 保存本周期快照，供下个周期计算 delta。
    guard->prevTargetDeg = targetDeg;
    guard->prevActualDeg = guard->filteredActualDeg;
    guard->prevServoPos = servoPos;
    return guard->faultActive != 0;
}

static uint32_t buildReleaseFaultBitmap(const ReleaseGuardState guards[ENCODER_TOTAL_NUM])
{
    uint32_t bitmap = 0;
    for (uint8_t i = 0; i < ENCODER_TOTAL_NUM; i++)
    {
        if (i == kJoint16Index) {
            continue;
        }
        if (guards[i].faultActive) {
            bitmap |= (1UL << i);
        }
    }
    return bitmap;
}

static bool shouldBlockReleaseByTendonGuard(const TaskSharedData_t* sharedData,
                                            uint8_t jointIndex,
                                            float targetDeg,
                                            float actualDeg,
                                            int32_t absNow,
                                            bool inputsValid)
{
    if (!sharedData || jointIndex >= ENCODER_TOTAL_NUM || !inputsValid) {
        return false;
    }
    if (!isfinite(targetDeg) || !isfinite(actualDeg)) {
        return false;
    }
    if (sharedData->tendon_guard_enabled[jointIndex] == 0) {
        return false;
    }

    const bool isReleaseCmd = (targetDeg < (actualDeg - kTendonGuardReleaseAngleEpsDeg));
    if (!isReleaseCmd) {
        return false;
    }

    const int8_t sign = (sharedData->tendon_guard_sign[jointIndex] < 0) ? -1 : 1;
    const int32_t x1Abs = (int32_t)sharedData->tendon_guard_x1_abs[jointIndex];
    if (sign > 0) {
        return absNow <= (x1Abs + kTendonGuardReleaseMarginCounts);
    }
    return absNow >= (x1Abs - kTendonGuardReleaseMarginCounts);
}

void taskSolver(void* parameter)
{
    TaskSharedData_t* sharedData = (TaskSharedData_t*)parameter;
    if (!sharedData) {
        vTaskDelete(NULL);
        return;
    }

    float localTargets[ENCODER_TOTAL_NUM] = {0.0f};
    float magAngles[ENCODER_TOTAL_NUM] = {0.0f};
    int32_t absolutePosition[ENCODER_TOTAL_NUM] = {0};
    int16_t outPulses[ENCODER_TOTAL_NUM] = {0};

    RemoteSensorData_t sensorData;
    MappedAngleData_t mappedData;
    uint8_t joint16DiffFaultCounter = 0;
    const int joint16PrimaryCh =
        findMotorChannel(jointMap[kJoint16Index].busIndex, jointMap[kJoint16Index].servoID);
    const int joint16SecondaryCh =
        findMotorChannel(joint16SecondaryMotor.busIndex, joint16SecondaryMotor.servoID);
    ReleaseGuardState releaseGuards[ENCODER_TOTAL_NUM];
    resetAllReleaseGuardStates(releaseGuards);
    uint32_t lastReleaseFaultResetToken = sharedData->reverse_release_fault_reset_token;
    sharedData->reverse_release_fault_bitmap = 0;
    uint8_t overloadHighCounters[SERVO_TOTAL_NUM] = {0};
    uint32_t lastOverloadFaultResetToken = sharedData->overload_fault_reset_token;
    sharedData->overload_fault_bitmap = 0;
    uint32_t lastServoBusDiagMs = 0;

#if SOLVER_DIAG_LOG_ENABLE
    uint32_t lastDiagLogMs = 0;
#endif

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t solverPeriodTicks = pdMS_TO_TICKS(10);
    uint8_t readBusPhase = 0;
    bool prevMotorOnline[SERVO_TOTAL_NUM] = {false};
    bool hotplugHoldMotor[SERVO_TOTAL_NUM] = {false};
    uint32_t lastMotorCommandToken = sharedData->motor_command_token;
    uint32_t lastMotorSweepCommandToken = sharedData->motor_sweep_command_token;
    uint32_t lastJointCommandToken = sharedData->joint_command_token;
    uint32_t lastPidParamsUpdateToken = sharedData->pid_params_update_token;
    uint8_t lastMotorDirectSource = sharedData->motor_direct_command_source;
    uint8_t debugJointCursor = 0;
    int16_t prevSweepRawTarget[SERVO_TOTAL_NUM] = {0};
    int32_t sweepExpandedTarget[SERVO_TOTAL_NUM] = {0};
    bool sweepAnchorValid[SERVO_TOTAL_NUM] = {false};
    ServoAngleData_t lastServoAngleData = {};
    ServoAngleData_t lastServoRawData = {};
    ServoTelemetryData_t lastServoTelemetryData = {};
    bool lastControlEnabled = false;

    while (1)
    {
        const uint32_t pidParamsUpdateToken = sharedData->pid_params_update_token;
        if (pidParamsUpdateToken != lastPidParamsUpdateToken)
        {
            float pidParams[2][PID_PARAMETER_NUM];
            memcpy(pidParams, (const void*)sharedData->pidParams, sizeof(pidParams));
            angleSolver.setPIDParams(pidParams);
            lastPidParamsUpdateToken = pidParamsUpdateToken;
        }

        const uint32_t motorCommandToken = sharedData->motor_command_token;
        if (motorCommandToken != lastMotorCommandToken)
        {
            memset(hotplugHoldMotor, 0, sizeof(hotplugHoldMotor));
            lastMotorCommandToken = motorCommandToken;
        }

        const uint32_t motorSweepCommandToken = sharedData->motor_sweep_command_token;
        if (motorSweepCommandToken != lastMotorSweepCommandToken)
        {
            memset(hotplugHoldMotor, 0, sizeof(hotplugHoldMotor));
            lastMotorSweepCommandToken = motorSweepCommandToken;
        }

        const uint32_t jointCommandToken = sharedData->joint_command_token;
        if (jointCommandToken != lastJointCommandToken)
        {
            memset(hotplugHoldMotor, 0, sizeof(hotplugHoldMotor));
            lastJointCommandToken = jointCommandToken;
        }

        const uint8_t motorDirectSource = sharedData->motor_direct_command_source;
        if (motorDirectSource != lastMotorDirectSource)
        {
            memset(sweepAnchorValid, 0, sizeof(sweepAnchorValid));
            lastMotorDirectSource = motorDirectSource;
        }

        const uint32_t releaseFaultResetToken = sharedData->reverse_release_fault_reset_token;
        if (releaseFaultResetToken != lastReleaseFaultResetToken)
        {
            resetAllReleaseGuardStates(releaseGuards);
            sharedData->reverse_release_fault_bitmap = 0;
            lastReleaseFaultResetToken = releaseFaultResetToken;
        }

        const uint32_t overloadFaultResetToken = sharedData->overload_fault_reset_token;
        if (overloadFaultResetToken != lastOverloadFaultResetToken)
        {
            memset(overloadHighCounters, 0, sizeof(overloadHighCounters));
            sharedData->overload_fault_bitmap = 0;
            lastOverloadFaultResetToken = overloadFaultResetToken;
        }

        bool busWritePending[NUM_BUSES] = {false};
        uint8_t readIds[NUM_BUSES][MAX_SERVOS_PER_BUS] = {0};
        uint8_t readCounts[NUM_BUSES] = {0};
        int16_t jointCmdPos[ENCODER_TOTAL_NUM] = {0};
        uint8_t jointCmdValid[ENCODER_TOTAL_NUM] = {0};

        // 阶段1：收集本周期需要读取的舵机列表。
        for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
        {
            addReadTarget(readIds, readCounts, motorMap[ch].busIndex, motorMap[ch].servoID);
        }

        // 阶段2：按总线执行批量同步读取，刷新反馈缓存。
        const uint8_t readStartBus = (readBusPhase == 0) ? 0 : 2;
        for (uint8_t offset = 0; offset < 2; offset++)
        {
            const uint8_t bus = (uint8_t)(readStartBus + offset);
            if (bus >= NUM_BUSES || readCounts[bus] == 0) {
                continue;
            }
            ServoBusManager* pBus = getBusByIndex(bus);
            if (pBus) {
                pBus->syncReadPositions(readIds[bus], readCounts[bus]);
            }
        }
        readBusPhase ^= 1;

        ServoAngleData_t servoData = lastServoAngleData;
        ServoAngleData_t servoRawData = lastServoRawData;
        ServoTelemetryData_t telemetryData = lastServoTelemetryData;
        servoData.timestamp = millis();
        servoRawData.timestamp = servoData.timestamp;
        telemetryData.timestamp = servoData.timestamp;

        for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
        {
            const uint8_t bus = motorMap[ch].busIndex;
            if (bus == readStartBus || bus == (uint8_t)(readStartBus + 1))
            {
                servoData.servoAngles[ch] = 0;
                servoRawData.servoRawPositions[ch] = 0;
                servoData.onlineStatus[ch] = 0;
                servoRawData.onlineStatus[ch] = 0;
                telemetryData.speed[ch] = 0;
                telemetryData.load[ch] = 0;
                telemetryData.voltage[ch] = 0;
                telemetryData.temperature[ch] = 0;
                telemetryData.onlineStatus[ch] = 0;
            }
        }

        for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
        {
            const uint8_t bus = motorMap[ch].busIndex;
            const uint8_t id = motorMap[ch].servoID;
            ServoBusManager* pBus = getBusByIndex(bus);
            if (pBus && pBus->isOnline(id))
            {
                const int32_t absPos = pBus->getAbsolutePosition(id);
                const int16_t rawPos = pBus->getRawPosition(id);
                const ServoFeedback& fb = pBus->getFeedback(id);
                servoData.servoAngles[ch] = absPos;
                servoRawData.servoRawPositions[ch] = rawPos;
                servoData.onlineStatus[ch] = 1;
                servoRawData.onlineStatus[ch] = 1;
                telemetryData.speed[ch] = fb.speed;
                telemetryData.load[ch] = fb.load;
                telemetryData.voltage[ch] = fb.voltage;
                telemetryData.temperature[ch] = fb.temperature;
                telemetryData.onlineStatus[ch] = 1;
            }
        }

        lastServoAngleData = servoData;
        lastServoRawData = servoRawData;
        lastServoTelemetryData = telemetryData;

        const uint32_t servoBusDiagNowMs = millis();
        if (servoBusDiagNowMs - lastServoBusDiagMs >= 500)
        {
            lastServoBusDiagMs = servoBusDiagNowMs;

            uint8_t busOnlineCounts[NUM_BUSES] = {0};
            for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
            {
                const uint8_t bus = motorMap[ch].busIndex;
                if (bus >= NUM_BUSES) {
                    continue;
                }
                if (servoData.onlineStatus[ch] != 0) {
                    busOnlineCounts[bus]++;
                }
            }

            Serial.printf(
                "[SERVO BUS DBG] phase=%u timeout=%u | "
                "bus0 read=%u online=%u | "
                "bus1 read=%u online=%u | "
                "bus2 read=%u online=%u | "
                "bus3 read=%u online=%u\r\n",
                (unsigned)readBusPhase,
                (unsigned)servoBus0.getSyncReadTimeoutMs(),
                (unsigned)readCounts[0], (unsigned)busOnlineCounts[0],
                (unsigned)readCounts[1], (unsigned)busOnlineCounts[1],
                (unsigned)readCounts[2], (unsigned)busOnlineCounts[2],
                (unsigned)readCounts[3], (unsigned)busOnlineCounts[3]
            );
        }

        if (sharedData->servoAngleQueue) {
            xQueueOverwrite(sharedData->servoAngleQueue, &servoData);
        }
        if (sharedData->servoRawQueue) {
            xQueueOverwrite(sharedData->servoRawQueue, &servoRawData);
        }
        if (sharedData->servoTelemetryQueue) {
            xQueueOverwrite(sharedData->servoTelemetryQueue, &telemetryData);
        }

        for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
        {
            const bool onlineNow = (servoData.onlineStatus[ch] != 0);
            if (onlineNow && !prevMotorOnline[ch]) {
                hotplugHoldMotor[ch] = true;
                sweepAnchorValid[ch] = false;
            }
            if (!onlineNow) {
                sweepAnchorValid[ch] = false;
            }
            prevMotorOnline[ch] = onlineNow;
        }

        uint32_t overloadFaultBitmap = sharedData->overload_fault_bitmap;
        if (sharedData->control_enabled != 0)
        {
            for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
            {
                const uint32_t bit = (1UL << ch);
                if ((overloadFaultBitmap & bit) != 0) {
                    continue;
                }

                if (servoData.onlineStatus[ch] == 0)
                {
                    overloadHighCounters[ch] = 0;
                    continue;
                }

                const int16_t loadMag = servoLoadMagnitude(telemetryData.load[ch]);
                if (loadMag >= kOverloadLoadHigh)
                {
                    if (overloadHighCounters[ch] < 255) {
                        overloadHighCounters[ch]++;
                    }
                    if (overloadHighCounters[ch] >= kOverloadHighCycles)
                    {
                        overloadFaultBitmap |= bit;
                        Serial.printf("[OVERLOAD] fault M%02u bus%u id%u load=%d/%d cycles=%u abs=%ld\r\n",
                                      ch,
                                      (unsigned)motorMap[ch].busIndex,
                                      (unsigned)motorMap[ch].servoID,
                                      loadMag,
                                      kOverloadLoadHigh,
                                      (unsigned)overloadHighCounters[ch],
                                      (long)servoData.servoAngles[ch]);
                    }
                }
                else
                {
                    overloadHighCounters[ch] = 0;
                }
            }
        }
        else
        {
            memset(overloadHighCounters, 0, sizeof(overloadHighCounters));
        }
        sharedData->overload_fault_bitmap = overloadFaultBitmap;

        // 阶段3：从舵机反馈构建“关节侧”绝对位置（闭环输入）。
        memset(absolutePosition, 0, sizeof(absolutePosition));
        for (uint8_t jointIndex = 0; jointIndex < ENCODER_TOTAL_NUM; jointIndex++)
        {
            const uint8_t bus = jointMap[jointIndex].busIndex;
            const uint8_t id = jointMap[jointIndex].servoID;
            const int ch = findMotorChannel(bus, id);
            if (ch >= 0 && servoData.onlineStatus[ch]) {
                absolutePosition[jointIndex] = servoData.servoAngles[ch];
            }
        }

        bool joint16DualFault = false;
        {
            const uint8_t pBus = jointMap[kJoint16Index].busIndex;
            const uint8_t pId = jointMap[kJoint16Index].servoID;
            const uint8_t sBus = joint16SecondaryMotor.busIndex;
            const uint8_t sId = joint16SecondaryMotor.servoID;
            const int pCh = findMotorChannel(pBus, pId);
            const int sCh = findMotorChannel(sBus, sId);
            const bool pOnline = (pCh >= 0) && (servoData.onlineStatus[pCh] != 0);
            const bool sOnline = (sCh >= 0) && (servoData.onlineStatus[sCh] != 0);

            if (pOnline && sOnline)
            {
                const int32_t p = servoData.servoAngles[pCh];
                const int32_t s = servoData.servoAngles[sCh];
                const int32_t sProj = -s + kJoint16SecondaryOffset;
                const int32_t fused = (p + sProj) / 2;
                const int32_t diff = (p >= sProj) ? (p - sProj) : (sProj - p);

                // 双反馈融合后的 joint16 位置用于闭环。
                absolutePosition[kJoint16Index] = fused;

                // 连续超差判故障，抑制单周期抖动误触发。
                if (diff > kJoint16DiffThresholdCounts) {
                    if (joint16DiffFaultCounter < 255) {
                        joint16DiffFaultCounter++;
                    }
                } else {
                    joint16DiffFaultCounter = 0;
                }
                joint16DualFault = (joint16DiffFaultCounter >= kJoint16DiffFaultCycles);
            }
            else
            {
                joint16DiffFaultCounter = 0;
                joint16DualFault = true;
            }
        }
        sharedData->joint16_dual_feedback_fault = joint16DualFault ? 1 : 0;

#if SOLVER_DIAG_LOG_ENABLE
        const uint32_t nowMs = millis();
        if (nowMs - lastDiagLogMs >= 500) {
            lastDiagLogMs = nowMs;
            const int pCh = findMotorChannel(jointMap[kJoint16Index].busIndex, jointMap[kJoint16Index].servoID);
            const int sCh = findMotorChannel(joint16SecondaryMotor.busIndex, joint16SecondaryMotor.servoID);
            const long pAbs = (pCh >= 0) ? (long)servoData.servoAngles[pCh] : 0;
            const long sAbs = (sCh >= 0) ? (long)servoData.servoAngles[sCh] : 0;
            Serial.printf("[Solver] j16 p=%ld s=%ld fault=%d\r\n", pAbs, sAbs, joint16DualFault ? 1 : 0);
        }
#endif

        bool canBusOnline = false;
        if (xQueuePeek(sharedData->canRxQueue, &sensorData, 0) == pdTRUE && sensorData.isValid) {
            const uint32_t nowMs = millis();
            canBusOnline = (nowMs - sensorData.timestamp) <= kCanBusOfflineTimeoutMs;
        }

        memset(&mappedData, 0, sizeof(mappedData));
        mappedData.timestamp = millis();
        mappedData.isValid = canBusOnline;

        if (canBusOnline)
        {
            for (int i = 0; i < ENCODER_TOTAL_NUM; i++)
            {
                if (sensorData.encoderValues[i] == kEncoderDisconnectRaw) {
                    mappedData.validFlags[i] = 0;
                    magAngles[i] = 0.0f;
                    continue;
                }

                const int32_t orientedRaw = orientEncoderRaw(sensorData.encoderValues[i], g_encoderDirection[i]);
                int32_t mappedCount = orientedRaw;
                if (g_jointCalibResult[i].success) {
                    const int32_t offset = getEncoderOffset((uint8_t)i);
                    const int32_t angleScope = g_jointCalibConfig[i].angleScope;
                    const int32_t bottomReserved = g_jointCalibConfig[i].bottomReserved;
                    int32_t delta = orientedRaw - offset + bottomReserved;
                    delta %= kEncoderModulo;
                    if (delta < 0) delta += kEncoderModulo;
                    if (delta > angleScope + kEncoderMarginCounts) {
                        delta -= kEncoderModulo;
                    }
                    mappedCount = delta - bottomReserved;
                }

                mappedData.angleValues[i] = clampMappedCountForProtocol(mappedCount);
                mappedData.validFlags[i] = 1;
                magAngles[i] = convertEncoderCountToDeg(mappedCount);
            }
        }

        if (sharedData->mappedAngleQueue) {
            xQueueOverwrite(sharedData->mappedAngleQueue, &mappedData);
        }

        if (xSemaphoreTake(sharedData->targetAnglesMutex, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            memcpy(localTargets, sharedData->targetAngles, sizeof(localTargets));
            xSemaphoreGive(sharedData->targetAnglesMutex);
        }
        const bool hostControlEnabled = (sharedData->control_enabled != 0);
        const bool controlEnabled = hostControlEnabled;
        const uint32_t jointPidEnableMask = sharedData->joint_pid_enable_mask;
        const bool jointPidMaskActive = (jointPidEnableMask != 0);
        const bool controlRisingEdge = controlEnabled && !lastControlEnabled;

        if (controlRisingEdge && sharedData->control_mode == CONTROL_MODE_DIRECT_MOTOR)
        {
            // Safety hold on ENABLE: never execute stale direct-motor targets from a prior session.
            for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++) {
                if (isServoAbsSaturated(servoData.servoAngles[ch])) {
                    sweepAnchorValid[ch] = false;
                    continue;
                }
                sharedData->motorTargetRaw[ch] = servoData.servoAngles[ch];
                sharedData->motorSweepTargetRaw[ch] = clampServoSingleTurnRaw(servoData.servoAngles[ch]);
                sweepExpandedTarget[ch] = servoData.servoAngles[ch];
                prevSweepRawTarget[ch] = clampServoSingleTurnRaw(servoData.servoAngles[ch]);
                sweepAnchorValid[ch] = true;
            }
            sharedData->motor_command_token++;
            sharedData->motor_sweep_command_token++;
            sharedData->motor_direct_command_generation++;
            sharedData->motor_direct_command_source = MOTOR_DIRECT_SOURCE_ABSOLUTE;
#if SOLVER_DIAG_LOG_ENABLE
            Serial.println("[Solver] ENABLE hold current direct-motor targets");
#endif
        }
        else if (controlRisingEdge && sharedData->control_mode == CONTROL_MODE_JOINT)
        {
            // Safety hold on ENABLE: joint targets start from the measured pose, not from zero.
            if (xSemaphoreTake(sharedData->targetAnglesMutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                for (uint8_t jointIndex = 0; jointIndex < ENCODER_TOTAL_NUM; jointIndex++) {
                    if (mappedData.validFlags[jointIndex] != 0) {
                        sharedData->targetAngles[jointIndex] = magAngles[jointIndex];
                        localTargets[jointIndex] = magAngles[jointIndex];
                    }
                }
                xSemaphoreGive(sharedData->targetAnglesMutex);
                sharedData->joint_command_token++;
            }
#if SOLVER_DIAG_LOG_ENABLE
            Serial.println("[Solver] ENABLE hold current joint targets");
#endif
        }
        lastControlEnabled = controlEnabled;

        // 仅关节控制模式下执行角度限幅（直控模式透传原始目标）。
        if (sharedData->control_mode == CONTROL_MODE_JOINT) {
            for (uint8_t jointIndex = 0; jointIndex < ENCODER_TOTAL_NUM; jointIndex++) {
                localTargets[jointIndex] = clampJointTargetDegByCalib(localTargets[jointIndex], jointIndex);
            }
        }

        // 阶段4：执行双环解算，得到每关节目标脉冲。
        angleSolver.compute(localTargets, magAngles, absolutePosition, outPulses);

        if (sharedData->control_mode == CONTROL_MODE_DIRECT_MOTOR)
        {
            // 直控模式：按 motorTargetRaw 下发；joint16 双反馈故障仅作用于主副舵机对。
            if (controlEnabled) {
                for (uint8_t ch = 0; ch < SERVO_TOTAL_NUM; ch++)
                {
                    const uint8_t bus = motorMap[ch].busIndex;
                    const uint8_t id = motorMap[ch].servoID;
                    ServoBusManager* pBus = getBusByIndex(bus);
                    if (!pBus) {
                        continue;
                    }

                    if ((sharedData->overload_fault_bitmap & (1UL << ch)) != 0)
                    {
                        if (pBus->isOnline(id)) {
                            const int16_t holdPos = clampServoPos(servoData.servoAngles[ch]);
                            pBus->setTarget(id, holdPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                            busWritePending[bus] = true;
                        }
                        continue;
                    }

                    if (isServoAbsSaturated(servoData.servoAngles[ch])) {
                        sweepAnchorValid[ch] = false;
                        continue;
                    }

                    int16_t targetPos = clampServoPos(servoData.servoAngles[ch]);
                    if (!hotplugHoldMotor[ch]) {
                        if (motorDirectSource == MOTOR_DIRECT_SOURCE_SWEEP) {
                            const int16_t rawTarget =
                                clampServoSingleTurnRaw(sharedData->motorSweepTargetRaw[ch]);
                            if (!sweepAnchorValid[ch]) {
                                sweepExpandedTarget[ch] =
                                    anchorSingleTurnSweepToCurrent(servoData.servoAngles[ch], rawTarget);
                                prevSweepRawTarget[ch] = rawTarget;
                                sweepAnchorValid[ch] = true;
                            } else if (rawTarget != prevSweepRawTarget[ch]) {
                                const int32_t d = (int32_t)rawTarget - (int32_t)prevSweepRawTarget[ch];
                                sweepExpandedTarget[ch] += wrapServoRawDelta(d);
                                prevSweepRawTarget[ch] = rawTarget;
                            }
                            targetPos = clampServoPos(sweepExpandedTarget[ch]);
                            sweepExpandedTarget[ch] = targetPos;
                        } else if (motorDirectSource == MOTOR_DIRECT_SOURCE_ABSOLUTE) {
                            sweepAnchorValid[ch] = false;
                            targetPos = clampServoPos((int32_t)sharedData->motorTargetRaw[ch]);
                        } else {
                            sweepAnchorValid[ch] = false;
                            targetPos = expandSingleTurnTargetNearCurrent(
                                servoData.servoAngles[ch],
                                clampServoSingleTurnRaw(sharedData->motorTargetRaw[ch])
                            );
                        }
                    } else {
                        sweepAnchorValid[ch] = false;
                    }

                    // Direct-motor bring-up note:
                    // The original block below held M16/M17 whenever joint16DualFault was active.
                    // That is safe for paired antagonist control, but it also prevents single-motor
                    // direct tests such as:
                    //   python thumb_j16_feedback_cli.py mplus --motor 17 ...
                    // Keep the original logic here for reference, but leave it disabled during
                    // single-motor wiring/direction/load verification.
                    //
                    // const bool isJoint16Motor =
                    //     ((int)ch == joint16PrimaryCh) || ((int)ch == joint16SecondaryCh);
                    // if (joint16DualFault && isJoint16Motor)
                    // {
                    //     if (pBus->isOnline(id)) {
                    //         const int16_t holdPos = clampServoPos(servoData.servoAngles[ch]);
                    //         pBus->setTarget(id, holdPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                    //         busWritePending[bus] = true;
                    //     }
                    //     continue;
                    // }

                    pBus->setTarget(id, targetPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                    busWritePending[bus] = true;
                }
            }
        }
        else
        {
            // 关节模式：按关节逐一评估急停条件并下发目标。
            for (uint8_t jointIndex = 0; jointIndex < ENCODER_TOTAL_NUM; jointIndex++)
            {
                const uint8_t bus = jointMap[jointIndex].busIndex;
                const uint8_t id = jointMap[jointIndex].servoID;
                ServoBusManager* pBus = getBusByIndex(bus);
                const int jointMotorCh = findMotorChannel(bus, id);
                const bool servoOnline = (jointMotorCh >= 0) && (servoData.onlineStatus[jointMotorCh] != 0);
                const bool mappedValid = canBusOnline && (mappedData.validFlags[jointIndex] != 0);
                const bool guardInputsValid = servoOnline && mappedValid;
                const bool overloadFaultActive =
                    ((jointMotorCh >= 0) &&
                     ((sharedData->overload_fault_bitmap & (1UL << (uint8_t)jointMotorCh)) != 0)) ||
                    ((jointIndex == kJoint16Index) &&
                     (joint16SecondaryCh >= 0) &&
                     ((sharedData->overload_fault_bitmap & (1UL << (uint8_t)joint16SecondaryCh)) != 0));
                bool releaseFaultActive = false;
                bool holdByTendonGuard = false;

                if (jointIndex != kJoint16Index)
                {
                    const int32_t servoPos =
                        (jointMotorCh >= 0) ? servoData.servoAngles[jointMotorCh] : absolutePosition[jointIndex];
#if REVERSE_GUARD_ENABLE
                    // Reverse/tendon guards use calibrated magnetic-encoder
                    // joint angles, so they must stay inactive until this
                    // joint has a valid boot/manual calibration result.
                    const bool reverseGuardCalibrationReady = g_jointCalibResult[jointIndex].success;
                    if (controlEnabled && reverseGuardCalibrationReady) {
                        releaseFaultActive = updateReleaseGuardState(&releaseGuards[jointIndex],
                                                                     localTargets[jointIndex],
                                                                     magAngles[jointIndex],
                                                                     servoPos,
                                                                     guardInputsValid);
                        holdByTendonGuard = shouldBlockReleaseByTendonGuard(
                            sharedData,
                            jointIndex,
                            localTargets[jointIndex],
                            magAngles[jointIndex],
                            absolutePosition[jointIndex],
                            guardInputsValid
                        );
                    }
#else
                    (void)servoPos;
#endif
                }

                bool emergency =
                    (!controlEnabled) ||
                    shouldEmergencyStop(canBusOnline, sensorData, mappedData, jointIndex) ||
                    overloadFaultActive;
                if (jointIndex == kJoint16Index) {
                    // Keep reporting joint16DualFault, but do not block the thumb
                    // antagonist feedback test path here. The CLI test starts from
                    // the current J16 angle so M16/M17 can be brought up safely.
                } else {
                    emergency = emergency || releaseFaultActive || holdByTendonGuard;
                }
                const bool hotplugHoldActive =
                    (jointMotorCh >= 0) &&
                    (jointMotorCh < SERVO_TOTAL_NUM) &&
                    hotplugHoldMotor[jointMotorCh];

                if (!pBus) {
                    continue;
                }

                if (!controlEnabled)
                {
                    // 未收到明确 START 前，不向舵机发送任何保持/控制命令。
                    continue;
                }

                if (jointPidMaskActive && ((jointPidEnableMask & (1UL << jointIndex)) == 0))
                {
                    // Single-joint PID test mode: only selected joints run PID.
                    // Non-selected joints are actively held at current absolute
                    // position so stale PID targets cannot move the rest of the hand.
                    if (pBus->isOnline(id)) {
                        const int16_t holdPos = clampServoPos(absolutePosition[jointIndex]);
                        pBus->setTarget(id, holdPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                        busWritePending[bus] = true;
                        jointCmdPos[jointIndex] = holdPos;
                        jointCmdValid[jointIndex] = 1;
                    }

                    if (jointIndex == kJoint16Index) {
                        ServoBusManager* pSecBus = getBusByIndex(joint16SecondaryMotor.busIndex);
                        if (pSecBus && pSecBus->isOnline(joint16SecondaryMotor.servoID)) {
                            const int secCh = findMotorChannel(joint16SecondaryMotor.busIndex, joint16SecondaryMotor.servoID);
                            const int16_t holdSec = (secCh >= 0) ? clampServoPos(servoData.servoAngles[secCh]) : 0;
                            pSecBus->setTarget(
                                joint16SecondaryMotor.servoID,
                                holdSec,
                                SERVO_TARGET_SPEED_DEFAULT,
                                SERVO_TARGET_ACC_DEFAULT
                            );
                            busWritePending[joint16SecondaryMotor.busIndex] = true;
                        }
                    }
                    continue;
                }

                if (emergency)
                {
                    // 急停策略：保持当前舵机位置，避免异常状态下继续运动。
                    if (pBus->isOnline(id)) {
                        const int16_t holdPos = clampServoPos(absolutePosition[jointIndex]);
                        pBus->setTarget(id, holdPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                        busWritePending[bus] = true;
                        jointCmdPos[jointIndex] = holdPos;
                        jointCmdValid[jointIndex] = 1;
                    }

                    if (jointIndex == kJoint16Index) {
                        ServoBusManager* pSecBus = getBusByIndex(joint16SecondaryMotor.busIndex);
                        if (pSecBus && pSecBus->isOnline(joint16SecondaryMotor.servoID)) {
                            const int secCh = findMotorChannel(joint16SecondaryMotor.busIndex, joint16SecondaryMotor.servoID);
                            const int16_t holdSec = (secCh >= 0) ? clampServoPos(servoData.servoAngles[secCh]) : 0;
                            pSecBus->setTarget(
                                joint16SecondaryMotor.servoID,
                                holdSec,
                                SERVO_TARGET_SPEED_DEFAULT,
                                SERVO_TARGET_ACC_DEFAULT
                            );
                            busWritePending[joint16SecondaryMotor.busIndex] = true;
                        }
                    }
                    continue;
                }

                if (hotplugHoldActive)
                {
                    if (pBus->isOnline(id)) {
                        const int16_t holdPos = clampServoPos(absolutePosition[jointIndex]);
                        pBus->setTarget(id, holdPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                        busWritePending[bus] = true;
                        jointCmdPos[jointIndex] = holdPos;
                        jointCmdValid[jointIndex] = 1;
                    }

                    if (jointIndex == kJoint16Index) {
                        ServoBusManager* pSecBus = getBusByIndex(joint16SecondaryMotor.busIndex);
                        if (pSecBus && pSecBus->isOnline(joint16SecondaryMotor.servoID)) {
                            const int secCh = findMotorChannel(joint16SecondaryMotor.busIndex, joint16SecondaryMotor.servoID);
                            const int16_t holdSec = (secCh >= 0) ? clampServoPos(servoData.servoAngles[secCh]) : 0;
                            pSecBus->setTarget(
                                joint16SecondaryMotor.servoID,
                                holdSec,
                                SERVO_TARGET_SPEED_DEFAULT,
                                SERVO_TARGET_ACC_DEFAULT
                            );
                            busWritePending[joint16SecondaryMotor.busIndex] = true;
                        }
                    }
                    continue;
                }

                    const int16_t targetPos = clampServoPos(outPulses[jointIndex]);
                pBus->setTarget(id, targetPos, SERVO_TARGET_SPEED_DEFAULT, SERVO_TARGET_ACC_DEFAULT);
                busWritePending[bus] = true;
                jointCmdPos[jointIndex] = targetPos;
                jointCmdValid[jointIndex] = 1;

                if (jointIndex == kJoint16Index) {
                    ServoBusManager* pSecBus = getBusByIndex(joint16SecondaryMotor.busIndex);
                    if (pSecBus) {
                        // joint16 拮抗下发：主舵机目标确定后，副舵机按反向映射与偏置补偿计算。
                        const int32_t secTarget = -((int32_t)targetPos) + kJoint16SecondaryOffset + kJoint16TensionBias;
                        pSecBus->setTarget(
                            joint16SecondaryMotor.servoID,
                            clampServoPos(secTarget),
                            SERVO_TARGET_SPEED_DEFAULT,
                            SERVO_TARGET_ACC_DEFAULT
                        );
                        busWritePending[joint16SecondaryMotor.busIndex] = true;
                    }
                }
            }
        }

        sharedData->reverse_release_fault_bitmap =
#if REVERSE_GUARD_ENABLE
            buildReleaseFaultBitmap(releaseGuards);
#else
            0;
#endif

        if (sharedData->jointDebugQueue)
        {
            // 调试上报：发送指定关节的目标/反馈/PID 输出与命令位置。
            const uint8_t jointIndex = kDebugJointIndices[debugJointCursor];
            debugJointCursor++;
            if (debugJointCursor >= kDebugJointCount) {
                debugJointCursor = 0;
            }

            if (jointIndex < ENCODER_TOTAL_NUM)
            {
                JointDebugData_t debugData;
                memset(&debugData, 0, sizeof(debugData));
                debugData.jointIndex = jointIndex;
                debugData.timestamp = millis();
                debugData.valid = (mappedData.validFlags[jointIndex] != 0) ? 1 : 0;
                debugData.targetDeg = localTargets[jointIndex];
                debugData.magActualDeg = magAngles[jointIndex];
                debugData.loop1Output = angleSolver.getPidOutput(jointIndex, 0);
                debugData.loop2Actual = (float)absolutePosition[jointIndex];
                debugData.loop2Output = angleSolver.getPidOutput(jointIndex, 1);
                debugData.cmdTargetPos = jointCmdPos[jointIndex];
                debugData.cmdValid = jointCmdValid[jointIndex];

                if (xQueueSend(sharedData->jointDebugQueue, &debugData, 0) != pdTRUE) {
                    JointDebugData_t drop;
                    xQueueReceive(sharedData->jointDebugQueue, &drop, 0);
                    xQueueSend(sharedData->jointDebugQueue, &debugData, 0);
                }
            }
        }

        // 阶段5：按总线统一 flush 本周期写缓存，降低串口占用。
        for (uint8_t bus = 0; bus < NUM_BUSES; bus++)
        {
            if (!busWritePending[bus]) {
                continue;
            }
            ServoBusManager* pBus = getBusByIndex(bus);
            if (pBus) {
                pBus->syncWriteAll();
            }
        }

        vTaskDelayUntil(&lastWakeTime, solverPeriodTicks);
    }
}
