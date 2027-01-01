// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <frc/vmxpi/can/VMXPiTitan.h>

#include <cmath>
#include <cstdint>
#include <utility>

using namespace frc;

static constexpr float kRpmScale = 100.0f; /* matches firmware RPM_SCALE (CAN_RPM_* and VMXPI_TITAN_SET_TARGET_VELOCITY) */

static bool UnpackRpmX100FromCanData(const uint8_t* data, float* out_rpm)
{
    if (out_rpm == nullptr)
        return false;
    *out_rpm = 0.0f;
    int32_t raw = static_cast<int32_t>(static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                                       (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
    *out_rpm = static_cast<float>(raw) / kRpmScale;
    return true;
}

VMXPiTitan::VMXPiTitan(const uint8_t& canID, const uint16_t& motorFreq, const float& distPerTick, std::shared_ptr<VMXPi> vmx)
    : vmx_(std::move(vmx))
    , canID_(canID)
    , motorFreq_(motorFreq)
    , distPerTick_(distPerTick)
{
    distPerTick_0 = distPerTick;
    distPerTick_1 = distPerTick;
    distPerTick_2 = distPerTick;
    distPerTick_3 = distPerTick;
    if (!vmx_ || !vmx_->IsOpen()) {
        if (!vmxpi::IsSimulation()) {
            vmxpi::LogMessage("VMXPiTitan", "VMXPi not open");
        }
        return;
    }
    canrxhandle = vmxpi::GetSharedCANReceiveStream();
    if (canrxhandle == 0) {
        vmxpi::LogMessage("VMXPiTitan", "shared CAN receive stream unavailable");
        return;
    }
    if (canID > 0 && canID < 64)
    {
        if (motorFreq <= 20000)
        {
            uint8_t data[8] = {
                0, static_cast<uint8_t>((motorFreq & 0xFF)), static_cast<uint8_t>((motorFreq >> 8)), 0, 0, 0, 0, 0};
            for (int i = 0; i < 4; i++)
            {
                data[0] = static_cast<uint8_t>(i); // motor #
                Write(GetAddress(VMXPI_TITAN_CONFIG_MOTOR), data, 0);
            }
        }
        else
        {
            vmxpi::LogMessage("VMXPiTitan", "motor frequency out of range (0..20000)");
        }
    }
    else
    {
        vmxpi::LogMessage("VMXPiTitan", "CAN ID out of range (1..63)");
    }
}

VMXPiTitan::~VMXPiTitan()
{
}

uint32_t VMXPiTitan::GetAddress(uint32_t addressBase) const
{
    return addressBase + canID_;
}

void VMXPiTitan::SetupEncoder(uint8_t encoder)
{
    ConfigureEncoder(encoder, distPerTick_);
    ResetEncoder(encoder);
}

bool VMXPiTitan::Write(uint32_t address, const uint8_t* data, int32_t periodMS)
{
    if (!vmx_ || !vmx_->IsOpen() || data == nullptr)
        return false;
    std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
    VMXCANMessage msg;
    msg.dataSize = 8;
    msg.setData(data, 8);
    msg.messageID = address;
    if (!vmx_->can.SendMessage(msg, periodMS, &vmxerr))
    {
        vmxpi::LogError("VMXPiTitan CAN send", vmxerr);
        return false;
    }
    return true;
}

bool VMXPiTitan::Read(uint32_t address, uint8_t* data)
{
    if (!vmx_ || !vmx_->IsOpen() || canrxhandle == 0 || data == nullptr)
        return false;
    std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
    VMXCANTimestampedMessage blackboard_msg;
    bool already_retrieved = false;
    uint64_t sys_timestamp = 0;
    if (!vmx_->can.GetBlackboardEntry(canrxhandle, address, blackboard_msg, sys_timestamp, already_retrieved, &vmxerr))
    {
        return false;
    }
    std::memcpy(data, blackboard_msg.data, 8);
    return true;
}

bool VMXPiTitan::ReadWithFreshFlag(uint32_t address, uint8_t* data, bool& is_fresh, uint64_t* out_timestamp_us)
{
    if (!vmx_ || !vmx_->IsOpen() || canrxhandle == 0 || data == nullptr)
        return false;
    std::lock_guard<std::recursive_mutex> lock{vmxpi::GetLock()};
    VMXCANTimestampedMessage blackboard_msg;
    uint64_t sys_timestamp = 0;
    bool already_retrieved = false;
    is_fresh = false;
    if (!vmx_->can.GetBlackboardEntry(canrxhandle, address, blackboard_msg, sys_timestamp, already_retrieved, &vmxerr))
    {
        return false;
    }
    std::memcpy(data, blackboard_msg.data, 8);
    if (out_timestamp_us != nullptr)
        *out_timestamp_us = sys_timestamp;
    is_fresh = !already_retrieved;
    return true;
}

bool VMXPiTitan::GetEncoderDistanceFresh(uint8_t motor, double& distance, bool& is_fresh, uint64_t* out_timestamp_us)
{
    uint8_t data[8] = {0};
    uint32_t addr;
    if      (motor == 0) addr = GetAddress(VMXPI_TITAN_ENCODER_0);
    else if (motor == 1) addr = GetAddress(VMXPI_TITAN_ENCODER_1);
    else if (motor == 2) addr = GetAddress(VMXPI_TITAN_ENCODER_2);
    else if (motor == 3) addr = GetAddress(VMXPI_TITAN_ENCODER_3);
    else                 addr = GetAddress(VMXPI_TITAN_ENCODER_0);
    if (!ReadWithFreshFlag(addr, data, is_fresh, out_timestamp_us))
        return false;
    int32_t count = static_cast<int32_t>(
        data[0] | (static_cast<uint32_t>(data[1]) << 8) |
        (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
    if ((motor == 0 && invertEncoder0) || (motor == 1 && invertEncoder1) ||
        (motor == 2 && invertEncoder2) || (motor == 3 && invertEncoder3))
        count *= -1;
    double dpt = 0.0;
    if      (motor == 0) dpt = distPerTick_0;
    else if (motor == 1) dpt = distPerTick_1;
    else if (motor == 2) dpt = distPerTick_2;
    else if (motor == 3) dpt = distPerTick_3;
    distance = count * dpt;
    return true;
}

void VMXPiTitan::Enable(bool enable)
{
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    // Both frames repeat until cancelled, so each direction must cancel the other.
    if (enable)
    {
        VMXPiTitan::Write(GetAddress(VMXPI_TITAN_DISABLED_FLAG), data, VMXCAN_SEND_PERIOD_STOP_REPEATING);
        VMXPiTitan::Write(GetAddress(VMXPI_TITAN_ENABLED_FLAG), data, VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS);
    }
    else
    {
        VMXPiTitan::Write(GetAddress(VMXPI_TITAN_ENABLED_FLAG), data, VMXCAN_SEND_PERIOD_STOP_REPEATING);
        VMXPiTitan::Write(GetAddress(VMXPI_TITAN_DISABLED_FLAG), data, VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS);
        for (int i = 0; i < 4; i++)
            lastDuty_[i] = 0;
    }
}

bool VMXPiTitan::EnsureTitanInfoCached()
{
    if (cached_titan_info_valid_)
        return true;
    uint8_t req[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    Write(GetAddress(VMXPI_TITAN_GET_TITAN_INFO), req, 0);
    if (Read(GetAddress(VMXPI_TITAN_RETURN_TITAN_INFO), cached_titan_info_))
    {
        cached_titan_info_valid_ = true;
        return true;
    }
    return false;
}

uint8_t VMXPiTitan::GetID()
{
    EnsureTitanInfoCached();
    return cached_titan_info_valid_ ? cached_titan_info_[0] : 0;
}

uint16_t VMXPiTitan::GetFrequency()
{
    uint8_t data[8] = {0};
    if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_RETURN_MOTOR_FREQUENCY), data))
        return 0;
    return static_cast<uint16_t>(data[0] | (data[1] << 8));
}

std::string VMXPiTitan::GetFirmwareVersion()
{
    if (!EnsureTitanInfoCached())
        return "Firmware Version: (read failed)";
    std::string result;
    result += "Firmware Version: [";
    result += std::to_string(cached_titan_info_[1]);
    result += ".";
    result += std::to_string(cached_titan_info_[2]);
    result += ".";
    result += std::to_string(cached_titan_info_[3]);
    result += "]";
    return result;
}

std::string VMXPiTitan::GetHardwareVersion()
{
    if (!EnsureTitanInfoCached())
        return "Hardware: (read failed)";
    if ((int)cached_titan_info_[4] == 1)
    {
        return "Hardware: VMXPiTitan Quad, Version: " + std::to_string(cached_titan_info_[5]);
    }
    else if ((int)cached_titan_info_[4] == 2)
    {
        return "Hardware: VMXPiTitan Small, Version: " + std::to_string(cached_titan_info_[5]);
    }
    else
    {
        return "Hardware: Type " + std::to_string((int)cached_titan_info_[4]) + ", Rev " +
               std::to_string((int)cached_titan_info_[5]) + " (unknown type)";
    }
}

float VMXPiTitan::GetControllerTemp()
{
    uint8_t data[8] = {0};
    if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_MCU_TEMP), data))
        return 0.0f;
    return data[0] + (data[1] / 100.0f);
}

bool VMXPiTitan::GetLimitSwitch(uint8_t motor, uint8_t direction)
{
    uint8_t data[8] = {0};
    VMXPiTitan::Read(GetAddress(VMXPI_TITAN_LIMIT_SWITCH), data);
    uint8_t index = 0;
    if (direction == 1)
    {
        index = (motor * 2) + 1;
    }
    else
    {
        index = (motor * 2);
    }
    if (data[index] == 1)
    {
        return true;
    }
    else
    {
        return false;
    }
}

bool VMXPiTitan::GetLimitSwitchesFresh(bool fwd[4], bool rev[4], bool& is_fresh, uint64_t* out_timestamp_us)
{
    uint8_t data[8] = {0};
    if (!ReadWithFreshFlag(GetAddress(VMXPI_TITAN_LIMIT_SWITCH), data, is_fresh, out_timestamp_us))
        return false;
    for (int i = 0; i < 4; i++) {
        fwd[i] = (data[i * 2]     == 1);
        rev[i] = (data[i * 2 + 1] == 1);
    }
    return true;
}

float VMXPiTitan::GetRPM(uint8_t motor)
{
    float v = 0.0f;
    TryGetRPM(motor, &v);
    return v;
}

bool VMXPiTitan::TryGetRPM(uint8_t motor, float* out_rpm)
{
    if (out_rpm == nullptr)
        return false;
    *out_rpm = 0.0f;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t addr;
    if (motor == 0)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_0);
    else if (motor == 1)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_1);
    else if (motor == 2)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_2);
    else if (motor == 3)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_3);
    else
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_0);
    if (!Read(addr, data))
        return false;
    UnpackRpmX100FromCanData(data, out_rpm);
    if ((motor == 0 && invertRPM0) ||
        (motor == 1 && invertRPM1) ||
        (motor == 2 && invertRPM2) ||
        (motor == 3 && invertRPM3))
        *out_rpm = -*out_rpm;
    return true;
}

bool VMXPiTitan::GetRPMFresh(uint8_t motor, float& rpm, bool& is_fresh, uint64_t* out_timestamp_us)
{
    rpm = 0.0f;
    uint8_t data[8] = {0};
    uint32_t addr;
    if (motor == 0)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_0);
    else if (motor == 1)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_1);
    else if (motor == 2)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_2);
    else if (motor == 3)
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_3);
    else
        addr = GetAddress(VMXPI_TITAN_CAN_RPM_0);
    if (!ReadWithFreshFlag(addr, data, is_fresh, out_timestamp_us))
        return false;
    UnpackRpmX100FromCanData(data, &rpm);
    if ((motor == 0 && invertRPM0) ||
        (motor == 1 && invertRPM1) ||
        (motor == 2 && invertRPM2) ||
        (motor == 3 && invertRPM3))
        rpm = -rpm;
    return true;
}

std::string VMXPiTitan::GetSerialNumber()
{
    uint8_t data1[8] = {0};
    uint8_t data2[8] = {0};
    uint8_t data3[8] = {0};
    std::stringstream stream1;
    std::stringstream stream2;
    std::stringstream stream3;
    if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_RETURN_WORD_1), data1) ||
        !VMXPiTitan::Read(GetAddress(VMXPI_TITAN_RETURN_WORD_2), data2) ||
        !VMXPiTitan::Read(GetAddress(VMXPI_TITAN_RETURN_WORD_3), data3))
        return "";
    int word1 = data1[0] + (data1[1] << 8) + (data1[2] << 16) + (data1[3] << 24);
    int word2 = data2[0] + (data2[1] << 8) + (data2[2] << 16) + (data2[3] << 24);
    int word3 = data3[0] + (data3[1] << 8) + (data3[2] << 16) + (data3[3] << 24);
    stream1 << std::setfill('0') << std::setw(8) << std::hex << std::uppercase << word1;
    stream2 << std::setfill('0') << std::setw(8) << std::hex << std::uppercase << word2;
    stream3 << std::setfill('0') << std::setw(8) << std::hex << std::uppercase << word3;
    std::string w1 = stream1.str();
    std::string w2 = stream2.str();
    std::string w3 = stream3.str();
    return (w1 + "-" + w2 + "-" + w3);
}

double VMXPiTitan::GetEncoderDistance(uint8_t motor)
{
    if (motor > 3)
        return -1.0;
    double dpt = 0.0;
    if (motor == 0) dpt = distPerTick_0;
    else if (motor == 1) dpt = distPerTick_1;
    else if (motor == 2) dpt = distPerTick_2;
    else dpt = distPerTick_3;
    return GetEncoderCount(motor) * dpt;
}

int32_t VMXPiTitan::GetEncoderCount(uint8_t motor)
{
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    int32_t ticks = 0;
    if (motor == 0)
    {
        if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_ENCODER_0), data))
            return 0;
        ticks = static_cast<int32_t>(static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                                     (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
        if (invertEncoder0)
        {
            ticks *= -1;
        }
    }
    else if (motor == 1)
    {
        if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_ENCODER_1), data))
            return 0;
        ticks = static_cast<int32_t>(static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                                     (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
        if (invertEncoder1)
        {
            ticks *= -1;
        }
    }
    else if (motor == 2)
    {
        if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_ENCODER_2), data))
            return 0;
        ticks = static_cast<int32_t>(static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                                     (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
        if (invertEncoder2)
        {
            ticks *= -1;
        }
    }
    else if (motor == 3)
    {
        if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_ENCODER_3), data))
            return 0;
        ticks = static_cast<int32_t>(static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) |
                                     (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24));
        if (invertEncoder3)
        {
            ticks *= -1;
        }
    }
    return ticks;
}

void VMXPiTitan::ConfigureEncoder(uint8_t motor, double cfg)
{
    if (motor == 0)
    {
        distPerTick_0 = cfg;
    }
    if (motor == 1)
    {
        distPerTick_1 = cfg;
    }
    if (motor == 2)
    {
        distPerTick_2 = cfg;
    }
    if (motor == 3)
    {
        distPerTick_3 = cfg;
    }
}

void VMXPiTitan::ResetEncoder(uint8_t motor)
{
    uint8_t data[8] = {motor, 0, 0, 0, 0, 0, 0, 0};
    VMXPiTitan::Write(GetAddress(VMXPI_TITAN_RESET_ENCODER), data, 0);
}

double VMXPiTitan::GetCypherAngle(uint8_t port)
{
    if (port > 3)
        return 0.0;
    uint8_t data[8] = {0};
    int index = port * 2;
    if (!VMXPiTitan::Read(GetAddress(VMXPI_TITAN_CYPHER_OUTPUT), data))
        return 0.0;
    return ((static_cast<double>(data[index]) + (static_cast<double>(data[index + 1] << 8))) / 100.0);
}

bool VMXPiTitan::GetCypherAnglesFresh(double angles[4], bool& is_fresh, uint64_t* out_timestamp_us)
{
    uint8_t data[8] = {0};
    if (!ReadWithFreshFlag(GetAddress(VMXPI_TITAN_CYPHER_OUTPUT), data, is_fresh, out_timestamp_us))
        return false;
    for (int i = 0; i < 4; i++)
        angles[i] = (static_cast<double>(data[i * 2]) + static_cast<double>(data[i * 2 + 1] << 8)) / 100.0;
    return true;
}

void VMXPiTitan::SetSpeed(uint8_t motor, double speedCfg)
{
    if (motor > 3)
        return;
    /* NaN slips past the clamps below and the int cast is undefined, so treat it as a stop. */
    if (!std::isfinite(speedCfg))
        speedCfg = 0.0;
    /* Apply invert (direction) for this channel. */
    if (motor == 0 && invertMotor0)
        speedCfg *= -1;
    else if (motor == 1 && invertMotor1)
        speedCfg *= -1;
    else if (motor == 2 && invertMotor2)
        speedCfg *= -1;
    else if (motor == 3 && invertMotor3)
        speedCfg *= -1;
    if (speedCfg > 1.0)
        speedCfg = 1.0;
    if (speedCfg < -1.0)
        speedCfg = -1.0;
    int duty = static_cast<int>(speedCfg >= 0 ? speedCfg * 100.0 : -speedCfg * 100.0);
    if (duty > 100)
        duty = 100;
    if (duty < 0)
        duty = 0;
    lastDuty_[motor] = static_cast<uint8_t>(duty);
    uint8_t inA, inB;
    if (speedCfg == 0.0) {
        inA = 1; inB = 1;                        // brake: both high = H-bridge short
    } else if (speedCfg > 0.0) {
        inA = 1; inB = 0;                        // forward
        lastDirection_ |= (1u << motor);
    } else {
        inA = 0; inB = 1;                        // reverse
        lastDirection_ &= ~(1u << motor);
    }
    /* VMXPiTitan format: one frame per motor [motor, duty, inA, inB] */
    uint8_t data[8] = {motor, static_cast<uint8_t>(duty), inA, inB, 0, 0, 0, 0};
    VMXPiTitan::Write(GetAddress(VMXPI_TITAN_SET_MOTOR_SPEED), data, 0);
}

void VMXPiTitan::SetSpeedAll(double duty)
{
    /* Same path as SetSpeed so sign, inversion and brake-on-zero match a per-motor command. */
    for (uint8_t m = 0; m < 4; m++)
        SetSpeed(m, duty);
}

void VMXPiTitan::InvertMotorDirection(uint8_t motor)
{
    if (motor == 0)
    {
        invertMotor0 = true;
    }
    if (motor == 1)
    {
        invertMotor1 = true;
    }
    if (motor == 2)
    {
        invertMotor2 = true;
    }
    if (motor == 3)
    {
        invertMotor3 = true;
    }
}

void VMXPiTitan::InvertMotorRPM(uint8_t motor)
{
    if (motor == 0)
    {
        invertRPM0 = true;
    }
    if (motor == 1)
    {
        invertRPM1 = true;
    }
    if (motor == 2)
    {
        invertRPM2 = true;
    }
    if (motor == 3)
    {
        invertRPM3 = true;
    }
}

void VMXPiTitan::InvertEncoderDirection(uint8_t motor)
{
    if (motor == 0)
    {
        invertEncoder0 = true;
    }
    if (motor == 1)
    {
        invertEncoder1 = true;
    }
    if (motor == 2)
    {
        invertEncoder2 = true;
    }
    if (motor == 3)
    {
        invertEncoder3 = true;
    }
}

void VMXPiTitan::InvertMotor(uint8_t motor)
{
    InvertMotorDirection(motor);
    InvertMotorRPM(motor);
    InvertEncoderDirection(motor);
}

float VMXPiTitan::GetTargetRPM(uint8_t motor)
{
    float v = 0.f;
    TryGetTargetRPM(motor, &v);
    return v;
}

bool VMXPiTitan::TryGetTargetRPM(uint8_t motor, float* out_rpm)
{
    if (out_rpm == nullptr || motor >= 4)
        return false;
    *out_rpm = 0.0f;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t addr;
    if (motor == 0)
        addr = GetAddress(VMXPI_TITAN_TARGET_RPM_0);
    else if (motor == 1)
        addr = GetAddress(VMXPI_TITAN_TARGET_RPM_1);
    else if (motor == 2)
        addr = GetAddress(VMXPI_TITAN_TARGET_RPM_2);
    else
        addr = GetAddress(VMXPI_TITAN_TARGET_RPM_3);
    if (!Read(addr, data))
        return false;
    UnpackRpmX100FromCanData(data, out_rpm);
    return true;
}

bool VMXPiTitan::TryGetTargetRPMFromAll(float targetRpm[4])
{
    if (targetRpm == nullptr)
        return false;
    bool ok = true;
    for (int m = 0; m < 4; m++)
    {
        if (!TryGetTargetRPM(m, &targetRpm[m]))
            ok = false;
    }
    return ok;
}

void VMXPiTitan::SetTargetVelocity(uint8_t motor, float velocityRpm)
{
    if (motor >= 4)
        return;
    float rpmScaled = std::isfinite(velocityRpm) ? velocityRpm * kRpmScale : 0.0f;
    /* Out-of-range float to int conversion is undefined, so clamp to what int32 can hold. */
    if (rpmScaled > static_cast<float>(INT32_MAX))
        rpmScaled = static_cast<float>(INT32_MAX);
    if (rpmScaled < static_cast<float>(INT32_MIN))
        rpmScaled = static_cast<float>(INT32_MIN);
    int32_t rpm32 =
        (rpmScaled >= 0.0f) ? static_cast<int32_t>(rpmScaled + 0.5f) : static_cast<int32_t>(rpmScaled - 0.5f);
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = static_cast<uint8_t>(rpm32 & 0xFF);
    data[2] = static_cast<uint8_t>((rpm32 >> 8) & 0xFF);
    data[3] = static_cast<uint8_t>((rpm32 >> 16) & 0xFF);
    data[4] = static_cast<uint8_t>((rpm32 >> 24) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_TARGET_VELOCITY), data, 0);
}

void VMXPiTitan::SetTargetDistance(uint8_t motor, int32_t distanceCounts)
{
    if (motor >= 4)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = static_cast<uint8_t>(distanceCounts & 0xFF);
    data[2] = static_cast<uint8_t>((distanceCounts >> 8) & 0xFF);
    data[3] = static_cast<uint8_t>((distanceCounts >> 16) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_TARGET_DISTANCE), data, 0);
}

void VMXPiTitan::SetTargetAngle(uint8_t motor, double angleDeg)
{
    if (motor >= 4 || !std::isfinite(angleDeg))
        return;
    if (angleDeg < angleLimitMin_[motor])
        angleDeg = angleLimitMin_[motor];
    if (angleDeg > angleLimitMax_[motor])
        angleDeg = angleLimitMax_[motor];
    uint16_t angle_x100 = static_cast<uint16_t>(angleDeg * 100.0);
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = static_cast<uint8_t>(angle_x100 & 0xFF);
    data[2] = static_cast<uint8_t>((angle_x100 >> 8) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_TARGET_ANGLE), data, 0);
}

void VMXPiTitan::SetPositionHold(uint8_t motor, bool hold)
{
    if (motor >= 4)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = hold ? 1 : 0;
    Write(GetAddress(VMXPI_TITAN_SET_POSITION_HOLD), data, 0);
}

void VMXPiTitan::SetEncoderResolution(uint8_t channel, uint16_t cpr)
{
    if (channel >= 4)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = channel;
    data[1] = static_cast<uint8_t>(cpr & 0xFF);
    data[2] = static_cast<uint8_t>((cpr >> 8) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_ENCODER_RESOLUTION), data, 0);
}

void VMXPiTitan::SetCurrentLimit(uint8_t channel, float limitAmps)
{
    if (channel >= 4)
        return;
    if (limitAmps < 0.0f)
        limitAmps = 0.0f;
    /* VMXPiTitan: send limit in 0.01A (e.g. 150 = 1.5A). */
    uint16_t limit_x100 = static_cast<uint16_t>(limitAmps * 100.0f);
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = channel;
    data[1] = static_cast<uint8_t>(limit_x100 & 0xFF);
    data[2] = static_cast<uint8_t>((limit_x100 >> 8) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_CURRENT_LIMIT), data, 0);
}

void VMXPiTitan::SetCurrentLimitMode(uint8_t channel, uint8_t mode)
{
    if (channel >= 4)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = channel;
    data[1] = (mode != 0) ? 1 : 0;
    Write(GetAddress(VMXPI_TITAN_SET_CURRENT_LIMIT_MODE), data, 0);
}

void VMXPiTitan::SetMotorStopMode(uint8_t mode)
{
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = mode;
    Write(GetAddress(VMXPI_TITAN_SET_MOTOR_STOP_MODE), data, 0);
}

void VMXPiTitan::SetPIDType(uint8_t type)
{
    if (type > VMXPI_TITAN_TITAN_PID_TYPE_MAX)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = VMXPI_TITAN_STUDICA_CAN_PIDTYPE_BROADCAST;
    data[1] = type;
    data[2] = VMXPI_TITAN_STUDICA_CAN_PIDTYPE_PAYLOAD_SIG;
    Write(GetAddress(VMXPI_TITAN_SET_PID_TYPE), data, 0);
}

void VMXPiTitan::SetMotorPIDType(uint8_t motor, uint8_t type)
{
    if (motor >= 4 || type > VMXPI_TITAN_TITAN_PID_TYPE_MAX)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = type;
    data[2] = VMXPI_TITAN_STUDICA_CAN_PIDTYPE_PAYLOAD_SIG;
    Write(GetAddress(VMXPI_TITAN_SET_PID_TYPE), data, 0);
}

void VMXPiTitan::AutotuneAll()
{
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    Write(GetAddress(VMXPI_TITAN_AUTOTUNE_ALL), data, 0);
}

void VMXPiTitan::AutotuneMotor(uint8_t motor)
{
    if (motor >= 4)
        return;
    uint8_t data[8] = {motor, 0, 0, 0, 0, 0, 0, 0};
    Write(GetAddress(VMXPI_TITAN_AUTOTUNE_MOTOR), data, 0);
}

void VMXPiTitan::SetSensitivity(uint8_t motor, uint8_t sensitivity)
{
    if (motor >= 4 || sensitivity > 10)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = sensitivity;
    Write(GetAddress(VMXPI_TITAN_SET_SENSITIVITY), data, 0);
}

void VMXPiTitan::SetCANSensorOsDelay(uint16_t periodMs)
{
    if (periodMs < 5u)
        periodMs = 5u;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = static_cast<uint8_t>(periodMs & 0xFFu);
    data[1] = static_cast<uint8_t>((periodMs >> 8) & 0xFFu);
    Write(GetAddress(VMXPI_TITAN_SET_CAN_SENSOR_OS_DELAY), data, 0);
}

void VMXPiTitan::DisableMotor(uint8_t motor)
{
    if (motor >= 4)
        return;
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    Write(GetAddress(VMXPI_TITAN_DISABLE_MOTOR), data, 0);
}

void VMXPiTitan::SetAngleLimits(uint8_t motor, double minAngleDeg, double maxAngleDeg)
{
    if (motor >= 4)
        return;
    if (minAngleDeg < 0.0)
        minAngleDeg = 0.0;
    if (minAngleDeg > 360.0)
        minAngleDeg = 360.0;
    if (maxAngleDeg < 0.0)
        maxAngleDeg = 0.0;
    if (maxAngleDeg > 360.0)
        maxAngleDeg = 360.0;
    if (minAngleDeg > maxAngleDeg)
    {
        double temp = minAngleDeg;
        minAngleDeg = maxAngleDeg;
        maxAngleDeg = temp;
    }

    angleLimitMin_[motor] = minAngleDeg;
    angleLimitMax_[motor] = maxAngleDeg;

    uint16_t min_x100 = static_cast<uint16_t>(minAngleDeg * 100.0);
    uint16_t max_x100 = static_cast<uint16_t>(maxAngleDeg * 100.0);
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    data[0] = motor;
    data[1] = static_cast<uint8_t>(min_x100 & 0xFF);
    data[2] = static_cast<uint8_t>((min_x100 >> 8) & 0xFF);
    data[3] = static_cast<uint8_t>(max_x100 & 0xFF);
    data[4] = static_cast<uint8_t>((max_x100 >> 8) & 0xFF);
    Write(GetAddress(VMXPI_TITAN_SET_ANGLE_LIMITS), data, 0);
}

void VMXPiTitan::GetAngleLimits(uint8_t motor, double& minDeg, double& maxDeg) const
{
    if (motor >= 4)
        return;
    minDeg = angleLimitMin_[motor];
    maxDeg = angleLimitMax_[motor];
}
