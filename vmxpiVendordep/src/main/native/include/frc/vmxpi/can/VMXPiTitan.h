// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <VMXPi.h>
#include <inttypes.h>
#include <iomanip>
#include <memory>

#include <frc/vmxpi/detail/VMXPiRuntime.h>
#include <sstream>
#include <stdio.h>
#include <string.h>

namespace frc
{

/* CAN address = VMXPI_TITAN_BASE + canID + (VMXPI_TITAN_OFFSET * index). GetAddress(index) at runtime. */
#define VMXPI_TITAN_BASE 0x020C0000u
#define VMXPI_TITAN_TITAN_OFFSET 64
#define VMXPI_TITAN_OFFSET VMXPI_TITAN_TITAN_OFFSET

/*
 * Enable/safe (VMXPiTitan device behavior – host must match):
 * - Device powers up disabled; host MUST call Enable(true) before any SetSpeed/SetTargetVelocity.
 * - VMXPI_TITAN_ENABLED_FLAG: device sets robotDisabled=0 and allows motor commands.
 * - VMXPI_TITAN_DISABLED_FLAG: device stops motors immediately and sets disabled.
 * - Any valid CAN message refreshes device "last RX" time; if no message for 200 ms → brake/coast + disabled, 10 s →
 * coast + disabled.
 * - VMXPI_TITAN_SET_MOTOR_SPEED is only applied when device is enabled (robotDisabled==0).
 * - When controlling via CAN, send commands (e.g. SetSpeed or SetTargetVelocity) at least every ~100 ms to avoid 200 ms
 * timeout.
 */
#define VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS 100 /* Send CAN at least this often when controlling to avoid device 200 ms timeout */

/* CAN API: address = VMXPI_TITAN_BASE + canID + (VMXPI_TITAN_OFFSET * index). Use GetAddress(XXX) to add canID. */
#define VMXPI_TITAN_DISABLED_FLAG VMXPI_TITAN_BASE
#define VMXPI_TITAN_ENABLED_FLAG VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 1)
#define VMXPI_TITAN_SET_MOTOR_SPEED VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 2)
#define VMXPI_TITAN_DISABLE_MOTOR VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 3)
#define VMXPI_TITAN_GET_TITAN_INFO VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 4)
#define VMXPI_TITAN_RETURN_TITAN_INFO VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 5)
#define VMXPI_TITAN_GET_UNIQUE_ID VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 6)
#define VMXPI_TITAN_RETURN_WORD_1 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 7)
#define VMXPI_TITAN_RETURN_WORD_2 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 8)
#define VMXPI_TITAN_RETURN_WORD_3 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 9)
#define VMXPI_TITAN_CONFIG_MOTOR VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 10)
#define VMXPI_TITAN_GET_MOTOR_FREQUENCY VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 11)
#define VMXPI_TITAN_RETURN_MOTOR_FREQUENCY VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 12)
#define VMXPI_TITAN_RESET_ENCODER VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 13)
#define VMXPI_TITAN_SET_CURRENT_LIMIT VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 14)
#define VMXPI_TITAN_SET_MOTOR_STOP_MODE VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 15)
#define VMXPI_TITAN_SET_TARGET_VELOCITY VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 16)
#define VMXPI_TITAN_SET_TARGET_DISTANCE VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 17)
#define VMXPI_TITAN_SET_ENCODER_RESOLUTION VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 18)
#define VMXPI_TITAN_SET_CURRENT_LIMIT_MODE VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 19)
#define VMXPI_TITAN_SET_PID_TYPE VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 20)
#define VMXPI_TITAN_AUTOTUNE_ALL VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 21)
#define VMXPI_TITAN_SET_SENSITIVITY VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 22)
#define VMXPI_TITAN_SET_TARGET_ANGLE VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 23)
#define VMXPI_TITAN_SET_POSITION_HOLD VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 24)
#define VMXPI_TITAN_GET_TARGET_RPM VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 25)
#define VMXPI_TITAN_SET_CAN_SENSOR_OS_DELAY VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 26)
#define VMXPI_TITAN_AUTOTUNE_MOTOR VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 27)
#define VMXPI_TITAN_SET_ANGLE_LIMITS VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 31)
#define VMXPI_TITAN_CYPHER_OUTPUT VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 36)
#define VMXPI_TITAN_ENCODER_0 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 37)
#define VMXPI_TITAN_ENCODER_1 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 38)
#define VMXPI_TITAN_ENCODER_2 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 39)
#define VMXPI_TITAN_ENCODER_3 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 40)
#define VMXPI_TITAN_CAN_RPM_0 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 41)
#define VMXPI_TITAN_CAN_RPM_1 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 42)
#define VMXPI_TITAN_CAN_RPM_2 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 43)
#define VMXPI_TITAN_CAN_RPM_3 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 44)
#define VMXPI_TITAN_LIMIT_SWITCH VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 45)
#define VMXPI_TITAN_MCU_TEMP VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 47)
#define VMXPI_TITAN_TARGET_RPM_0 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 48)
#define VMXPI_TITAN_TARGET_RPM_1 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 49)
#define VMXPI_TITAN_TARGET_RPM_2 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 50)
#define VMXPI_TITAN_TARGET_RPM_3 VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * 51)

/* Titan2 PID type (VMXPI_TITAN_SET_PID_TYPE) */
#define VMXPI_TITAN_TITAN_PID_TYPE_OFF 0u     /* No internal closed-loop; duty via VMXPI_TITAN_SET_MOTOR_SPEED / open loop */
#define VMXPI_TITAN_TITAN_PID_TYPE_LEGACY 1u  /* user Kp/Ki/Kd path */
#define VMXPI_TITAN_TITAN_PID_TYPE_MCV2 2u    /* MCV2 cascade control */
#define VMXPI_TITAN_TITAN_PID_TYPE_MAX 2u     /* Max valid PID type (for validation) */
/* PID type is in data[1]; data[2] signature distinguishes from legacy layout (type in data[0]). */
#ifndef VMXPI_TITAN_STUDICA_CAN_PIDTYPE_PAYLOAD_SIG
#define VMXPI_TITAN_STUDICA_CAN_PIDTYPE_PAYLOAD_SIG 0xC3u
#define VMXPI_TITAN_STUDICA_CAN_PIDTYPE_BROADCAST 0xFFu
#endif
/** VMXPI_TITAN_RETURN_TITAN_INFO data[1] (firmware VERSION_MAJOR): 1 = original VMXPiTitan, 2 = Titan2 (MCV2-capable). */
#define VMXPI_TITAN_TITAN_INFO_VERSION_MAJOR_1 1u
#define VMXPI_TITAN_TITAN_INFO_VERSION_MAJOR_2 2u

    class VMXPiTitan
    {
        public:
            VMXPiTitan(const uint8_t& canID, const uint16_t& motorFreq, const float& distPerTick,
                  std::shared_ptr<VMXPi> vmx = vmxpi::GetSharedVMXPi());
            ~VMXPiTitan();
            /** Enable(true): send VMXPI_TITAN_ENABLED_FLAG so device allows motor commands. Enable(false): send VMXPI_TITAN_DISABLED_FLAG,
             * motors stop immediately. Call Enable(true) before any SetSpeed/SetTargetVelocity. */
            void Enable(bool enable);
            void SetupEncoder(uint8_t encoder);
            uint8_t GetID();
            uint16_t GetFrequency();
            std::string GetFirmwareVersion();
            std::string GetHardwareVersion();
            float GetControllerTemp();
            bool GetLimitSwitch(uint8_t motor, uint8_t direction);
            /** Read all 8 limit switch states (4 motors × fwd/rev) in one frame read. fwd[i] and rev[i] are raw */
            bool GetLimitSwitchesFresh(bool fwd[4], bool rev[4], bool& is_fresh, uint64_t* out_timestamp_us = nullptr);
            float GetRPM(uint8_t motor);
            /** Returns true if a RPM frame was read; false if no frame (Blackboard empty for that ID). Fills *out_rpm. */
            bool TryGetRPM(uint8_t motor, float* out_rpm);
            /** RPM read with VMX blackboard freshness. */
            bool GetRPMFresh(uint8_t motor, float& rpm, bool& is_fresh, uint64_t* out_timestamp_us = nullptr);
            std::string GetSerialNumber();
            double GetEncoderDistance(uint8_t motor);
            int32_t GetEncoderCount(uint8_t motor);
            /** Encoder distance (metres, distPerTick applied) with VMX blackboard freshness. Single read. */
            bool GetEncoderDistanceFresh(uint8_t motor, double& distance, bool& is_fresh, uint64_t* out_timestamp_us = nullptr);
            void ConfigureEncoder(uint8_t motor, double cfg);
            void ResetEncoder(uint8_t motor);
            double GetCypherAngle(uint8_t port);
            /** Read all 4 Cypher angles in one frame read. angles[i] is in degrees. */
            bool GetCypherAnglesFresh(double angles[4], bool& is_fresh, uint64_t* out_timestamp_us = nullptr);
            /** VMXPI_TITAN_SET_MOTOR_SPEED (one frame per motor). Only applied when device is enabled; resend within
             * VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS to avoid 200 ms timeout. */
            void SetSpeed(uint8_t motor, double speedCfg);
            /** Set all 4 channels to the same duty (-1..1). Calls SetSpeed per motor, so each channel's inversion
             * applies. Resend within VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS when holding. */
            void SetSpeedAll(double duty);
            void InvertMotorDirection(uint8_t motor);
            void InvertMotorRPM(uint8_t motor);
            void InvertEncoderDirection(uint8_t motor);
            void InvertMotor(uint8_t motor);

            /** Set target RPM; negative = reverse. PID (or MCV2) drives motor via setMotorSpeed(..., inA, inB). */
            void SetTargetVelocity(uint8_t motor, float velocityRpm);
            /** Read back velocity target for one motor (VMXPI_TITAN_TARGET_RPM_0..3 blackboard). data[0..3] = int32 LE RPM×100. */
            float GetTargetRPM(uint8_t motor);
            bool TryGetTargetRPM(uint8_t motor, float* out_rpm);
            /** Read all four target RPMs via per-motor blackboard IDs (no VMXPI_TITAN_GET_TARGET_RPM stream drain). */
            bool TryGetTargetRPMFromAll(float targetRpm[4]);
            void SetTargetDistance(uint8_t motor, int32_t distanceCounts);
            void SetTargetAngle(uint8_t motor, double angleDeg);
            void SetPositionHold(uint8_t motor, bool hold);
            void SetEncoderResolution(uint8_t channel, uint16_t cpr);
            void SetCurrentLimit(uint8_t channel, float limitAmps);
            void SetCurrentLimitMode(uint8_t channel, uint8_t mode);
            void SetMotorStopMode(uint8_t mode);
            /** Broadcast PID mode (legacy-compatible global): same type on all motors. */
            void SetPIDType(uint8_t type);
            /** Per-motor PID type (0=OFF, 1=legacy, 2=MCV2 cascade). */
            void SetMotorPIDType(uint8_t motor, uint8_t type);
            void AutotuneAll();
            void AutotuneMotor(uint8_t motor);
            void SetSensitivity(uint8_t motor, uint8_t sensitivity);
            /** Set CAN sensor transmit task period in ms (firmware minimum 5). Persisted to EEPROM. */
            void SetCANSensorOsDelay(uint16_t periodMs);
            void DisableMotor(uint8_t motor);
            /** Set cypher max angle limits for a specific motor. */
            void SetAngleLimits(uint8_t motor, double minDeg, double maxDeg);
            /** Get the angle limits for a specific motor. */
            void GetAngleLimits(uint8_t motor, double& minDeg, double& maxDeg) const;

        private:
            std::shared_ptr<VMXPi> vmx_;
            uint8_t canID_;
            uint16_t motorFreq_;
            uint8_t nEncoder_;
            float distPerTick_;

            /** Build CAN ID for this device: addressBase + canID_. addressBase = VMXPI_TITAN_BASE + (VMXPI_TITAN_OFFSET * n). */
            uint32_t GetAddress(uint32_t addressBase) const;

            VMXCANReceiveStreamHandle canrxhandle = 0;
            VMXErrorCode vmxerr = 0;
            bool Write(uint32_t address, const uint8_t* data, int32_t periodMS);
            bool Read(uint32_t address, uint8_t* data);
            /** VMX blackboard read; is_fresh=true when a new CAN frame arrived */
            bool ReadWithFreshFlag(uint32_t address, uint8_t* data, bool& is_fresh,
                                   uint64_t* out_timestamp_us = nullptr);
            /** Cache VMXPI_TITAN_RETURN_TITAN_INFO so GetID/GetFirmwareVersion/GetHardwareVersion share one read (VMX Blackboard
             * may only serve one consume per ID). */
            uint8_t cached_titan_info_[8] = {0};
            bool cached_titan_info_valid_ = false;
            bool EnsureTitanInfoCached();
            /** VMXPI_TITAN_SET_MOTOR_SPEED (same as VMXPiTitan): one frame per motor: data[0]=motor, data[1]=duty, data[2]=inA,
             * data[3]=inB. */
            uint8_t lastDuty_[4] = {0, 0, 0, 0};
            uint8_t lastDirection_ = 0x0F; /* all forward */
            // Motor Flags
            bool invertMotor0 = false;
            bool invertRPM0 = false;
            bool invertEncoder0 = false;
            bool invertMotor1 = false;
            bool invertRPM1 = false;
            bool invertEncoder1 = false;
            bool invertMotor2 = false;
            bool invertRPM2 = false;
            bool invertEncoder2 = false;
            bool invertMotor3 = false;
            bool invertRPM3 = false;
            bool invertEncoder3 = false;

            // Encoder stuff
            double distPerTick_0 = 0;
            double distPerTick_1 = 0;
            double distPerTick_2 = 0;
            double distPerTick_3 = 0;

            double angleLimitMin_[4] = {0.0, 0.0, 0.0, 0.0};
            double angleLimitMax_[4] = {360.0, 360.0, 360.0, 360.0};
    };

} // namespace frc
