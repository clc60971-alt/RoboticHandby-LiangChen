#include "CalibrationTask.h"

#include <math.h>
#include <string.h>

#include "AngleSolver.h"
#include "JointCalibrationProfile.h"
#include "ServoBusManager.h"

// CalibrationTask 模块职责：
// 1) 管理关节标定参数与标定结果；
// 2) 提供单关节自动标定流程；
// 3) 在当前测试阶段，支持手工标定结果注入并停用自动标定任务。
//
// 数据来源约束：
// - 编码器原始值来自 canRxQueue（RemoteSensorData_t）；
// - 舵机运动与反馈来自 ServoBusManager；
// - 标定状态通过 g_calibrationUIStatus 对上位机可见。

extern ServoBusManager servoBus0;
extern ServoBusManager servoBus1;
extern ServoBusManager servoBus2;
extern ServoBusManager servoBus3;
extern JointMapItem jointMap[ENCODER_TOTAL_NUM];
extern volatile uint8_t g_calibrationUIStatus;

// 全局标定配置与结果（按关节索引 0~ENCODER_TOTAL_NUM-1）。
JointCalibrationConfig g_jointCalibConfig[ENCODER_TOTAL_NUM];
JointCalibrationResult g_jointCalibResult[ENCODER_TOTAL_NUM];

// 编码器安装方向：+1 为正向安装，-1 为反向安装。
// 所有角度映射前都需通过该表统一方向，避免同一动作出现正负号不一致。
int8_t g_encoderDirection[ENCODER_TOTAL_NUM] = {
    1, -1, -1, 1,
    1, -1, -1, 1,
    1, -1, -1, 1,
    1, -1, -1, 1,
    1,  1, -1, -1, 1
};

// 手工回退 offset 表：
// 当自动标定结果不可用时，AngleSolver 会读取该表作为零偏。
int32_t g_encoderOffsetManual[ENCODER_TOTAL_NUM] = {0};

static const uint8_t kJoint16Index = 16;
static const int32_t kJoint16SecondaryOffsetDefault = 0;
static const int32_t kJoint16TensionBiasDefault = 0;

// joint16 双舵机标定约束默认配置：
// 主舵机 bus3-id17，副舵机 bus3-id18，默认偏置为0。
JointDualServoConstraint g_joint16DualServoConstraint = {
    1,
    kJoint16Index,
    3,
    17,
    3,
    18,
    kJoint16SecondaryOffsetDefault,
    kJoint16TensionBiasDefault
};

// 测试模式手工 encoderMax 表（单位：编码器计数）。
// 约定：值为 0 表示该关节未提供手工标定数据。
static const uint8_t kTestJointCount = ENCODER_TOTAL_NUM;
static const int32_t kManualEncoderMax[kTestJointCount] = {
    12037, 12636, 9174, 12822,
    12440, 9738, 3500, 1232,
    3339, 2425, 12643, 6464,
    8930, 1353, 8687, 12757,
    0, 6542, 6480, 10115, 6535
};

static const int32_t kEncoderModulo = 16384;
static const int32_t kEncoderHalfTurn = kEncoderModulo / 2;

// Boot tighten calibration trial:
// Set to 1 only for a controlled bench test; startup will move the selected servo.
static const uint8_t kBootTightenCalibrationEnable = 1;
static const uint8_t kBootTightenJointIndex = 10;  // J10 / M08 in the current test map.
static const uint32_t kBootTightenMaxSearchMs = 20000;
static const int32_t kBootTightenMaxTravelCounts = 8000;
static const int32_t kBootTightenSpeedCountsPerSec = 400;
static const uint16_t kBootTightenServoSpeed = 400;
static const uint8_t kBootTightenServoAcc = 20;
static const uint32_t kBootTightenLoopMs = 20;
static const uint32_t kBootTightenWindowMs = 200;
static const int32_t kBootTightenWindowServoDeltaCounts = 50;
static const float kBootTightenFollowArmDeg = 5.0f;
static const float kBootTightenStallActualDeg = 0.5f;
static const int16_t kBootTightenLoadHigh = 175;
static const uint32_t kBootTightenTraceMs = 200;

// 按安装方向统一编码器原始值方向，输出范围 [0, modulo)。
static int32_t orientEncoderRaw(uint16_t rawValue, int8_t direction) {
    int32_t oriented = (int32_t)rawValue & (kEncoderModulo - 1);
    if (direction < 0) {
        oriented = (kEncoderModulo - oriented) & (kEncoderModulo - 1);
    }
    return oriented;
}

static float encoderDeltaToDeg(int32_t encoderDelta) {
    return (float)encoderDelta * 360.0f / (float)kEncoderModulo;
}

static int16_t servoLoadMagnitude(int16_t rawLoad) {
    int16_t mag = rawLoad;
    if (mag < 0) {
        mag = -mag;
    }
    // Feetech load may encode direction in bit 10. Keep only magnitude.
    return (int16_t)(mag & 0x03FF);
}

static int16_t clampToServoPos(int32_t value);

static void holdServoAtCurrentPosition(ServoBusManager* pBus,
                                       uint8_t servoId,
                                       int32_t currentAbs,
                                       uint16_t speed,
                                       uint8_t acc) {
    if (!pBus) {
        return;
    }
    pBus->setTarget(servoId, clampToServoPos(currentAbs), speed, acc);
    pBus->syncWriteAll();
}

// 将 busIndex 映射为总线对象；非法索引返回 NULL。
static ServoBusManager* getBusByIndex(uint8_t busIndex) {
    switch (busIndex) {
        case 0: return &servoBus0;
        case 1: return &servoBus1;
        case 2: return &servoBus2;
        case 3: return &servoBus3;
        default: return NULL;
    }
}

// 舵机绝对位置限幅，防止下发超出协议/硬件安全范围的目标值。
static int16_t clampToServoPos(int32_t value) {
    if (value > 30719) return 30719;
    if (value < -30719) return -30719;
    return (int16_t)value;
}

// 获取关节双舵机约束：
// - 当前仅 joint16 返回有效约束；
// - 其余关节返回 false，调用方按单舵机流程处理。
bool getJointDualServoConstraint(uint8_t jointIndex, JointDualServoConstraint* out) {
    if (!out) {
        return false;
    }
    if (g_joint16DualServoConstraint.enabled != 0 &&
        g_joint16DualServoConstraint.jointIndex == jointIndex) {
        *out = g_joint16DualServoConstraint;
        return true;
    }
    return false;
}

// 由主舵机目标推导副舵机目标（拮抗关系）：
// secondary = -primary + secondaryOffset + tensionBias。
bool computeSecondaryServoTargetForJoint(uint8_t jointIndex,
                                         int32_t primaryTarget,
                                         int16_t* outSecondaryTarget) {
    if (!outSecondaryTarget) {
        return false;
    }
    JointDualServoConstraint cfg;
    if (!getJointDualServoConstraint(jointIndex, &cfg)) {
        return false;
    }
    // 副舵机目标按拮抗关系计算。
    const int32_t secondaryTarget = -primaryTarget + cfg.secondaryOffset + cfg.tensionBias;
    *outSecondaryTarget = clampToServoPos(secondaryTarget);
    return true;
}

// 计算目标与当前编码器差值，并在整圈边界处做环绕归一化（最短路径）。
static int32_t wrapEncoderDelta(int32_t target, int32_t actual) {
    int32_t delta = target - actual;
    while (delta > kEncoderHalfTurn) delta -= kEncoderModulo;
    while (delta < -kEncoderHalfTurn) delta += kEncoderModulo;
    return delta;
}

// 从 CAN 最新快照读取关节编码器值，并做方向统一。
// 失败条件：队列无数据、数据无效、关节报错、参数越界。
static bool readLatestEncoderRaw(TaskSharedData_t* sharedData, uint8_t jointIndex, int32_t* outEncoder) {
    if (!sharedData || !outEncoder || jointIndex >= ENCODER_TOTAL_NUM) return false;

    RemoteSensorData_t sensorData;
    if (xQueuePeek(sharedData->canRxQueue, &sensorData, 0) != pdTRUE) return false;
    if (!sensorData.isValid) return false;
    if (sensorData.errorFlags[jointIndex]) return false;

    *outEncoder = orientEncoderRaw(sensorData.encoderValues[jointIndex], g_encoderDirection[jointIndex]);
    return true;
}

// 标定后回退动作：
// 将关节移动到 angleReserved 预留角度，避免长时间停在机械限位附近。
// 成功返回 true；超时或反馈不可用返回 false（不影响标定主结果已写回）。
static bool moveJointToReserved(TaskSharedData_t* sharedData,
                                ServoBusManager* pBus,
                                uint8_t servoId,
                                uint8_t jointIndex,
                                const JointCalibrationConfig& cfg,
                                int32_t offset) {
    if (!sharedData || !pBus) return false;

    const int32_t targetEncoder = offset + cfg.angleReserved;
    const uint8_t ids[] = {servoId};
    const uint32_t beginMs = millis();

    while (millis() - beginMs < 3000) {
        int32_t currentEncoder = 0;
        if (!readLatestEncoderRaw(sharedData, jointIndex, &currentEncoder)) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        int32_t encoderErr = wrapEncoderDelta(targetEncoder, currentEncoder);
        if (abs((int)encoderErr) <= 6) {
            return true;
        }

        if (pBus->syncReadPositions(ids, 1) <= 0) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        const int32_t currentServoPos = pBus->getAbsolutePosition(servoId);
        int32_t step = encoderErr / 8;
        if (step == 0) step = (encoderErr > 0) ? 1 : -1;

        int32_t stepLimit = (int32_t)abs((int)cfg.tightenStep) * 3;
        if (stepLimit < 1) stepLimit = 1;
        if (step > stepLimit) step = stepLimit;
        if (step < -stepLimit) step = -stepLimit;

        const int16_t targetPos = clampToServoPos(currentServoPos + step);
        pBus->setTarget(servoId, targetPos, cfg.tightenSpeed, cfg.tightenAcc);
        JointDualServoConstraint dualCfg;
        if (getJointDualServoConstraint(jointIndex, &dualCfg)) {
            ServoBusManager* pSecBus = getBusByIndex(dualCfg.secondaryBusIndex);
            int16_t secTarget = 0;
            if (pSecBus && computeSecondaryServoTargetForJoint(jointIndex, targetPos, &secTarget)) {
                pSecBus->setTarget(dualCfg.secondaryServoID, secTarget, cfg.tightenSpeed, cfg.tightenAcc);
                pSecBus->syncWriteAll();
            }
        }
        pBus->syncWriteAll();
        vTaskDelay(pdMS_TO_TICKS(cfg.settleMs));
    }

    return false;
}

// 装载默认标定参数（来自 profile 表）。
void initDefaultCalibrationConfig(JointCalibrationConfig* cfg, uint8_t count) {
    loadJointCalibrationProfile(cfg, count);
}

// 测试模式初始化：
// 1) 装载默认配置；
// 2) 用手工 encoderMax 推导 offset/angleMax；
// 3) 将可用结果同步到手工回退表；
// 4) 保持标定状态为 IDLE（自动标定任务关闭）。
void initManualCalibrationForTest(void) {
    initDefaultCalibrationConfig(g_jointCalibConfig, ENCODER_TOTAL_NUM);
    memset(g_jointCalibResult, 0, sizeof(g_jointCalibResult));
    memset(g_encoderOffsetManual, 0, sizeof(g_encoderOffsetManual));

    for (uint8_t i = 0; i < kTestJointCount; i++) {
        const JointCalibrationConfig& cfg = g_jointCalibConfig[i];
        JointCalibrationResult& out = g_jointCalibResult[i];

        out.encoderMax = kManualEncoderMax[i];
        out.offset = out.encoderMax - cfg.angleScope + cfg.bottomReserved;
        out.angleMax = cfg.angleScope - cfg.bottomReserved - cfg.topReserved;
        // 约定：encoderMax == 0 代表该关节未提供有效手工标定数据。
        out.success = (out.encoderMax != 0);

        // 同步写入回退表，便于调试阶段统一读取路径。
        g_encoderOffsetManual[i] = out.offset;
    }

    // 当前测试阶段不运行自动标定任务。
    g_joint16DualServoConstraint.enabled = 1;
    g_joint16DualServoConstraint.jointIndex = kJoint16Index;
    g_joint16DualServoConstraint.primaryBusIndex = jointMap[kJoint16Index].busIndex;
    g_joint16DualServoConstraint.primaryServoID = jointMap[kJoint16Index].servoID;
    g_joint16DualServoConstraint.secondaryBusIndex = joint16SecondaryMotor.busIndex;
    g_joint16DualServoConstraint.secondaryServoID = joint16SecondaryMotor.servoID;
    g_joint16DualServoConstraint.secondaryOffset = kJoint16SecondaryOffsetDefault;
    g_joint16DualServoConstraint.tensionBias = kJoint16TensionBiasDefault;

    g_calibrationUIStatus = CALIB_STATUS_IDLE;
}

// 单关节自动标定主流程：
// - 逐步“收紧”舵机直到负载跨阈值，判定触及机械限位；
// - 读取该时刻编码器值作为 encoderMax；
// - 根据配置推导 offset/angleMax，并尝试回退到预留角度。
// 返回 false 的典型原因：参数非法、总线不可用、编码器读取失败、超时未触发阈值。
bool runSingleJointCalibration(TaskSharedData_t* sharedData,
                               uint8_t jointIndex,
                               const JointCalibrationConfig& cfg,
                               JointCalibrationResult* out) {
    if (!sharedData || !out || jointIndex >= ENCODER_TOTAL_NUM) return false;

    out->success = false;
    out->encoderMax = 0;
    out->offset = 0;
    out->angleMax = 0;

    const uint8_t bus = jointMap[jointIndex].busIndex;
    const uint8_t servoId = jointMap[jointIndex].servoID;
    ServoBusManager* pBus = getBusByIndex(bus);
    if (!pBus) return false;

    const uint8_t ids[] = {servoId};
    pBus->syncReadPositions(ids, 1);
    int16_t commandPos = clampToServoPos(pBus->getAbsolutePosition(servoId));

    bool seenBelowThreshold = false;
    const uint32_t searchBeginMs = millis();
    uint32_t lastCalibLogMs = searchBeginMs;

    Serial.printf("[CALIB] START J%02u bus%u id%u startPos=%d step=%d speed=%u acc=%u settle=%u loadThreshold=%d maxSearchMs=%lu\n",
                  jointIndex,
                  bus,
                  servoId,
                  commandPos,
                  cfg.tightenStep,
                  cfg.tightenSpeed,
                  cfg.tightenAcc,
                  cfg.settleMs,
                  cfg.loadThreshold,
                  (unsigned long)cfg.maxSearchMs);

    while (millis() - searchBeginMs < cfg.maxSearchMs) {
        // 每轮按 tightenStep 推进一步，0 步长会被强制为 1，避免死循环。
        int32_t tightenStep = (int32_t)cfg.tightenStep;
        if (tightenStep == 0) tightenStep = 1;
        commandPos = clampToServoPos((int32_t)commandPos + tightenStep);
        pBus->setTarget(servoId, commandPos, cfg.tightenSpeed, cfg.tightenAcc);
        JointDualServoConstraint dualCfg;
        if (getJointDualServoConstraint(jointIndex, &dualCfg)) {
            ServoBusManager* pSecBus = getBusByIndex(dualCfg.secondaryBusIndex);
            int16_t secTarget = 0;
            if (pSecBus && computeSecondaryServoTargetForJoint(jointIndex, commandPos, &secTarget)) {
                pSecBus->setTarget(dualCfg.secondaryServoID, secTarget, cfg.tightenSpeed, cfg.tightenAcc);
                pSecBus->syncWriteAll();
            }
        }
        pBus->syncWriteAll();
        vTaskDelay(pdMS_TO_TICKS(cfg.settleMs));

        const int16_t load = pBus->readLoad(servoId);
        const uint32_t nowMs = millis();
        if ((nowMs - lastCalibLogMs) >= 250) {
            lastCalibLogMs = nowMs;
            Serial.printf("[CALIB] TRACE J%02u pos=%d load=%d threshold=%d seenBelow=%u elapsed=%lu\n",
                          jointIndex,
                          commandPos,
                          load,
                          cfg.loadThreshold,
                          seenBelowThreshold ? 1 : 0,
                          (unsigned long)(nowMs - searchBeginMs));
        }
        // 采用“先低后高”的边沿触发，降低启动瞬态噪声导致的误判概率。
        if (load < cfg.loadThreshold) {
            seenBelowThreshold = true;
        }

        if (seenBelowThreshold && load >= cfg.loadThreshold) {
            int32_t encoderMax = 0;
            if (!readLatestEncoderRaw(sharedData, jointIndex, &encoderMax)) {
                Serial.printf("[CALIB] FAIL J%02u loadTrigger=%d but encoder unavailable\n",
                              jointIndex,
                              load);
                return false;
            }

            out->encoderMax = encoderMax;
            out->offset = encoderMax - cfg.angleScope + cfg.bottomReserved;
            out->angleMax = cfg.angleScope - cfg.bottomReserved - cfg.topReserved;
            out->success = true;
            Serial.printf("[CALIB] SUCCESS J%02u bus%u id%u pos=%d load=%d encoderMax=%ld offset=%ld angleMax=%ld\n",
                          jointIndex,
                          bus,
                          servoId,
                          commandPos,
                          load,
                          (long)out->encoderMax,
                          (long)out->offset,
                          (long)out->angleMax);

            // 标定成功后尝试回退到预留角；即使回退失败，也保持成功结果。
            moveJointToReserved(sharedData, pBus, servoId, jointIndex, cfg, out->offset);
            return true;
        }
    }

    Serial.printf("[CALIB] FAIL J%02u timeout after %lu ms\n",
                  jointIndex,
                  (unsigned long)(millis() - searchBeginMs));
    return false;
}

static bool runBootTightenCalibration(TaskSharedData_t* sharedData, uint8_t jointIndex) {
    if (!sharedData || jointIndex >= ENCODER_TOTAL_NUM) {
        Serial.println("[BOOT TIGHTEN] invalid sharedData or joint index");
        return false;
    }

    const uint8_t bus = jointMap[jointIndex].busIndex;
    const uint8_t servoId = jointMap[jointIndex].servoID;
    ServoBusManager* pBus = getBusByIndex(bus);
    if (!pBus) {
        Serial.println("[BOOT TIGHTEN] invalid servo bus");
        return false;
    }

    const uint8_t ids[] = {servoId};
    if (pBus->syncReadPositions(ids, 1) <= 0 || !pBus->isOnline(servoId)) {
        Serial.printf("[BOOT TIGHTEN] M%02u/J%02u servo offline\n", servoId - 1, jointIndex);
        return false;
    }

    int32_t startEncoder = 0;
    if (!readLatestEncoderRaw(sharedData, jointIndex, &startEncoder)) {
        Serial.printf("[BOOT TIGHTEN] J%02u encoder unavailable\n", jointIndex);
        return false;
    }

    const int32_t startAbs = pBus->getAbsolutePosition(servoId);
    int32_t commandAbs = startAbs;
    int32_t windowStartAbs = startAbs;
    int32_t windowStartEncoder = startEncoder;
    uint32_t windowStartMs = millis();
    uint32_t lastCommandMs = windowStartMs;
    const uint32_t beginMs = windowStartMs;
    int32_t commandRemainder = 0;
    bool followArmed = false;
    uint32_t lastTraceMs = beginMs;

    Serial.printf("[BOOT TIGHTEN] start M%02u J%02u bus%u id%u abs=%ld speed=%ld cps servoSpeed=%u acc=%u windowMs=%lu winAbs>=%ld stallDeg<=%.3f loadHigh>=%d followArmDeg=%.3f\n",
                  servoId - 1,
                  jointIndex,
                  bus,
                  servoId,
                  (long)startAbs,
                  (long)kBootTightenSpeedCountsPerSec,
                  kBootTightenServoSpeed,
                  kBootTightenServoAcc,
                  (unsigned long)kBootTightenWindowMs,
                  (long)kBootTightenWindowServoDeltaCounts,
                  kBootTightenStallActualDeg,
                  kBootTightenLoadHigh,
                  kBootTightenFollowArmDeg);

    while ((millis() - beginMs) < kBootTightenMaxSearchMs) {
        const uint32_t nowMs = millis();
        const uint32_t dtMs = nowMs - lastCommandMs;
        if (dtMs >= kBootTightenLoopMs) {
            const int32_t stepNumerator =
                (int32_t)dtMs * kBootTightenSpeedCountsPerSec + commandRemainder;
            const int32_t stepCounts = stepNumerator / 1000;
            commandRemainder = stepNumerator % 1000;
            if (stepCounts > 0) {
                commandAbs += stepCounts;
                pBus->setTarget(servoId,
                                clampToServoPos(commandAbs),
                                kBootTightenServoSpeed,
                                kBootTightenServoAcc);
                pBus->syncWriteAll();
            }
            lastCommandMs = nowMs;
        }

        if (pBus->syncReadPositions(ids, 1) <= 0 || !pBus->isOnline(servoId)) {
            holdServoAtCurrentPosition(pBus, servoId, commandAbs, kBootTightenServoSpeed, kBootTightenServoAcc);
            Serial.printf("[BOOT TIGHTEN] stop: M%02u offline\n", servoId - 1);
            return false;
        }

        int32_t currentEncoder = 0;
        if (!readLatestEncoderRaw(sharedData, jointIndex, &currentEncoder)) {
            holdServoAtCurrentPosition(pBus,
                                       servoId,
                                       pBus->getAbsolutePosition(servoId),
                                       kBootTightenServoSpeed,
                                       kBootTightenServoAcc);
            Serial.printf("[BOOT TIGHTEN] stop: J%02u encoder lost\n", jointIndex);
            return false;
        }

        const int32_t currentAbs = pBus->getAbsolutePosition(servoId);
        const int32_t totalAbsDelta = currentAbs - startAbs;
        const float totalAngleDeltaDeg =
            fabsf(encoderDeltaToDeg(wrapEncoderDelta(currentEncoder, startEncoder)));
        const int16_t loadRaw = pBus->getFeedback(servoId).load;
        const int16_t loadMag = servoLoadMagnitude(loadRaw);

        if ((nowMs - lastTraceMs) >= kBootTightenTraceMs) {
            lastTraceMs = nowMs;
            Serial.printf("[BOOT TIGHTEN] TRACE M%02u J%02u cmd=%ld abs=%ld total_abs=%ld total_deg=%.3f rawLoad=%d loadMag=%d armed=%u elapsed=%lu\n",
                          servoId - 1,
                          jointIndex,
                          (long)commandAbs,
                          (long)currentAbs,
                          (long)totalAbsDelta,
                          totalAngleDeltaDeg,
                          loadRaw,
                          loadMag,
                          followArmed ? 1 : 0,
                          (unsigned long)(nowMs - beginMs));
        }

        if (!followArmed && totalAngleDeltaDeg >= kBootTightenFollowArmDeg) {
            followArmed = true;
            windowStartAbs = currentAbs;
            windowStartEncoder = currentEncoder;
            windowStartMs = nowMs;
            Serial.printf("[BOOT TIGHTEN] FOLLOW_ARMED M%02u J%02u abs=%ld angle_delta=%.3f load=%d\n",
                          servoId - 1,
                          jointIndex,
                          (long)currentAbs,
                          totalAngleDeltaDeg,
                          loadMag);
        }

        if (totalAbsDelta >= kBootTightenMaxTravelCounts) {
            holdServoAtCurrentPosition(pBus, servoId, currentAbs, kBootTightenServoSpeed, kBootTightenServoAcc);
            Serial.printf("[BOOT TIGHTEN] stop: max travel M%02u J%02u abs=%ld angle_delta=%.3f load=%d\n",
                          servoId - 1,
                          jointIndex,
                          (long)currentAbs,
                          totalAngleDeltaDeg,
                          loadMag);
            return false;
        }

        if (followArmed && (nowMs - windowStartMs) >= kBootTightenWindowMs) {
            const int32_t windowAbsDelta = currentAbs - windowStartAbs;
            const float windowAngleDeltaDeg =
                fabsf(encoderDeltaToDeg(wrapEncoderDelta(currentEncoder, windowStartEncoder)));
            const bool servoStillTightening = windowAbsDelta >= kBootTightenWindowServoDeltaCounts;
            const bool angleStalled = windowAngleDeltaDeg <= kBootTightenStallActualDeg;
            const bool loadHigh = loadMag >= kBootTightenLoadHigh;

            Serial.printf("[BOOT TIGHTEN] CHECK M%02u J%02u abs=%ld win_abs=%ld/%ld win_deg=%.3f/%.3f rawLoad=%d load=%d/%d cond servo=%u angle=%u load=%u\n",
                          servoId - 1,
                          jointIndex,
                          (long)currentAbs,
                          (long)windowAbsDelta,
                          (long)kBootTightenWindowServoDeltaCounts,
                          windowAngleDeltaDeg,
                          kBootTightenStallActualDeg,
                          loadRaw,
                          loadMag,
                          kBootTightenLoadHigh,
                          servoStillTightening ? 1 : 0,
                          angleStalled ? 1 : 0,
                          loadHigh ? 1 : 0);

            if (servoStillTightening && angleStalled && loadHigh) {
                holdServoAtCurrentPosition(pBus,
                                           servoId,
                                           currentAbs,
                                           kBootTightenServoSpeed,
                                           kBootTightenServoAcc);
                const JointCalibrationConfig& cfg = g_jointCalibConfig[jointIndex];
                JointCalibrationResult& out = g_jointCalibResult[jointIndex];
                out.encoderMax = currentEncoder;
                out.offset = out.encoderMax - cfg.angleScope + cfg.bottomReserved;
                out.angleMax = cfg.angleScope - cfg.bottomReserved - cfg.topReserved;
                out.success = true;
                g_encoderOffsetManual[jointIndex] = out.offset;

                const int32_t mappedCount = currentEncoder - out.offset;
                const float mappedDeg = encoderDeltaToDeg(mappedCount);
                Serial.printf("[BOOT TIGHTEN] TIGHT_FOUND M%02u J%02u abs=%ld win_abs=%ld win_deg=%.3f total_deg=%.3f rawLoad=%d load=%d\n",
                              servoId - 1,
                              jointIndex,
                              (long)currentAbs,
                              (long)windowAbsDelta,
                              windowAngleDeltaDeg,
                              totalAngleDeltaDeg,
                              loadRaw,
                              loadMag);
                Serial.printf("[BOOT TIGHTEN] CALIB_RESULT J%02u encoderMax=%ld offset=%ld angleMax=%ld mappedDeg=%.3f\n",
                              jointIndex,
                              (long)out.encoderMax,
                              (long)out.offset,
                              (long)out.angleMax,
                              mappedDeg);
                return true;
            }

            windowStartAbs = currentAbs;
            windowStartEncoder = currentEncoder;
            windowStartMs = nowMs;
        }

        vTaskDelay(pdMS_TO_TICKS(kBootTightenLoopMs));
    }

    const int32_t finalAbs = pBus->getAbsolutePosition(servoId);
    holdServoAtCurrentPosition(pBus, servoId, finalAbs, kBootTightenServoSpeed, kBootTightenServoAcc);
    Serial.printf("[BOOT TIGHTEN] stop: timeout M%02u J%02u abs=%ld\n",
                  servoId - 1,
                  jointIndex,
                  (long)finalAbs);
    return false;
}

void taskServoCalibration(void* parameter) {
    TaskSharedData_t* sharedData = (TaskSharedData_t*)parameter;

    if (kBootTightenCalibrationEnable != 0) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        g_calibrationUIStatus = CALIB_STATUS_RUNNING;
        Serial.printf("[BOOT TIGHTEN] enabled: trial joint J%02u\n", kBootTightenJointIndex);
        const bool ok = runBootTightenCalibration(sharedData, kBootTightenJointIndex);
        g_calibrationUIStatus = ok ? CALIB_STATUS_SUCCESS : CALIB_STATUS_FAILED;
    } else {
        // Current test stage: automatic calibration is disabled by default.
        g_calibrationUIStatus = CALIB_STATUS_IDLE;
    }
    vTaskDelete(NULL);
    return;
    // 当前测试阶段：自动标定任务占位关闭，避免后台自主运动影响联调。
    g_calibrationUIStatus = CALIB_STATUS_IDLE;
    vTaskDelete(NULL);
}
