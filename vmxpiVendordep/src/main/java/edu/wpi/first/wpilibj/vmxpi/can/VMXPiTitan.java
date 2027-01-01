// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.can;

import com.studica.vmx.VMXCANMessage;
import com.studica.vmx.VMXCANTimestampedMessage;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;
import java.math.BigInteger;

/** Host-side driver for the VMXPiTitan motor controller over CAN. */
public class VMXPiTitan implements AutoCloseable {
  private static final long kBase = 0x020C0000L;
  private static final long kOffset = 64L;

  private static final int kDisabledFlag = 0;
  private static final int kEnabledFlag = 1;
  private static final int kSetMotorSpeed = 2;
  private static final int kDisableMotor = 3;
  private static final int kGetTitanInfo = 4;
  private static final int kReturnTitanInfo = 5;
  private static final int kReturnWord1 = 7;
  private static final int kReturnWord2 = 8;
  private static final int kReturnWord3 = 9;
  private static final int kConfigMotor = 10;
  private static final int kReturnMotorFrequency = 12;
  private static final int kResetEncoder = 13;
  private static final int kSetCurrentLimit = 14;
  private static final int kSetMotorStopMode = 15;
  private static final int kSetTargetVelocity = 16;
  private static final int kSetTargetDistance = 17;
  private static final int kSetEncoderResolution = 18;
  private static final int kSetCurrentLimitMode = 19;
  private static final int kSetPidType = 20;
  private static final int kAutotuneAll = 21;
  private static final int kSetSensitivity = 22;
  private static final int kSetTargetAngle = 23;
  private static final int kSetPositionHold = 24;
  private static final int kSetCanSensorOsDelay = 26;
  private static final int kAutotuneMotor = 27;
  private static final int kSetAngleLimits = 31;
  private static final int kCypherOutput = 36;
  private static final int kEncoderBase = 37;
  private static final int kCanRpmBase = 41;
  private static final int kLimitSwitch = 45;
  private static final int kMcuTemp = 47;
  private static final int kTargetRpmBase = 48;

  private static final int kPidTypeOff = 0;
  public static final int kPidTypeLegacy = 1;
  public static final int kPidTypeMcv2 = 2;
  private static final int kPidTypeMax = 2;
  private static final int kPidTypeBroadcast = 0xFF;
  private static final int kPidTypePayloadSig = 0xC3;

  private static final int kStopRepeating = -1;
  // Must match VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS in VMXPiTitan.h.
  static final int kKeepAlivePeriodMs = 100;
  private static final float kRpmScale = 100.0f;

  private final VMXPi m_vmx;
  private final int m_canId;
  private final double[] m_distPerTickMotor = new double[4];
  private final boolean[] m_invertMotor = new boolean[4];
  private final boolean[] m_invertRpm = new boolean[4];
  private final boolean[] m_invertEncoder = new boolean[4];
  private final byte[] m_lastDuty = new byte[4];
  private final byte[] m_cachedTitanInfo = new byte[8];
  private volatile boolean m_cachedTitanInfoValid;
  private final double[] m_angleLimitMin = {0.0, 0.0, 0.0, 0.0};
  private final double[] m_angleLimitMax = {360.0, 360.0, 360.0, 360.0};

  @SuppressWarnings("PMD.ImmutableField")
  private boolean m_open;

  /**
   * Constructor.
   *
   * @param canID device CAN ID (1..63)
   * @param motorFreq PWM frequency in Hz (0..20000)
   * @param distPerTick encoder distance per tick
   */
  public VMXPiTitan(int canID, int motorFreq, double distPerTick) {
    m_canId = canID & 0xFF;
    for (int i = 0; i < 4; i++) {
      m_distPerTickMotor[i] = distPerTick;
    }
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      if (VMXPiRuntime.getCANReceiveStream() == 0) {
        return;
      }
      if (m_canId <= 0 || m_canId >= 64) {
        return;
      }
      if (motorFreq > 20000) {
        return;
      }
      byte[] data = new byte[8];
      data[1] = (byte) (motorFreq & 0xFF);
      data[2] = (byte) ((motorFreq >> 8) & 0xFF);
      for (int i = 0; i < 4; i++) {
        data[0] = (byte) i;
        write(address(kConfigMotor), data, 0);
      }
      m_open = true;
    }
  }

  /** Returns the address for can id. */
  public static long getAddressForCanID(int canID, int index) {
    return kBase + kOffset * index + (canID & 0xFF);
  }

  /** Returns the address. */
  public long getAddress(int index) {
    return getAddressForCanID(m_canId, index);
  }

  private long address(int index) {
    return getAddressForCanID(m_canId, index);
  }

  /** Returns whether open. */
  public boolean isOpen() {
    return m_open;
  }

  private boolean write(long canAddress, byte[] data, int periodMs) {
    synchronized (VMXPiRuntime.getLock()) {
      if (!m_open || m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      VMXCANMessage message = new VMXCANMessage();
      try {
        message.setMessageID(canAddress);
        message.setData(data);
        message.setDataSize((short) 8);
        int[] error = new int[1];
        if (!m_vmx.getCAN().SendMessage(message, periodMs, error)) {
          VMXPiRuntime.logError("Titan CAN send", error[0]);
          return false;
        }
        return true;
      } finally {
        message.delete();
      }
    }
  }

  private byte[] read(long canAddress) {
    ReadResult result = readInternal(canAddress);
    return result == null ? null : result.data;
  }

  @SuppressWarnings("MemberName")
  private static final class ReadResult {
    final byte[] data;
    final boolean fresh;
    final long timestampUs;

    ReadResult(byte[] data, boolean fresh, long timestampUs) {
      this.data = data.clone();
      this.fresh = fresh;
      this.timestampUs = timestampUs;
    }
  }

  private ReadResult readInternal(long canAddress) {
    synchronized (VMXPiRuntime.getLock()) {
      if (!m_open || m_vmx == null || !m_vmx.IsOpen()) {
        return null;
      }
      long stream = VMXPiRuntime.getCANReceiveStream();
      if (stream == 0) {
        return null;
      }
      VMXCANTimestampedMessage message = new VMXCANTimestampedMessage();
      try {
        BigInteger[] sysTimestamp = new BigInteger[1];
        boolean[] alreadyRetrieved = new boolean[1];
        int[] error = new int[1];
        if (!m_vmx
            .getCAN()
            .GetBlackboardEntry(
                stream, canAddress, message, sysTimestamp, alreadyRetrieved, error)) {
          return null;
        }
        byte[] data = message.getData();
        long timestampUs = sysTimestamp[0] != null ? sysTimestamp[0].longValue() : 0L;
        if (timestampUs == 0L && message.getSysTimeStampUS() != null) {
          timestampUs = message.getSysTimeStampUS().longValue();
        }
        return new ReadResult(data, !alreadyRetrieved[0], timestampUs);
      } finally {
        message.delete();
      }
    }
  }

  /** Performs the enable operation. */
  public void enable(boolean enable) {
    byte[] data = new byte[8];
    if (enable) {
      write(address(kDisabledFlag), data, kStopRepeating);
      write(address(kEnabledFlag), data, kKeepAlivePeriodMs);
    } else {
      write(address(kEnabledFlag), data, kStopRepeating);
      write(address(kDisabledFlag), data, kKeepAlivePeriodMs);
      for (int i = 0; i < 4; i++) {
        m_lastDuty[i] = 0;
      }
    }
  }

  /** Sets the up encoder. */
  public void setupEncoder(int encoder) {
    configureEncoder(encoder, m_distPerTickMotor[clampMotor(encoder)]);
    resetEncoder(encoder);
  }

  private static int clampMotor(int motor) {
    return motor >= 0 && motor < 4 ? motor : 0;
  }

  private boolean ensureTitanInfoCached() {
    if (m_cachedTitanInfoValid) {
      return true;
    }
    write(address(kGetTitanInfo), new byte[8], 0);
    byte[] data = read(address(kReturnTitanInfo));
    if (data != null) {
      System.arraycopy(data, 0, m_cachedTitanInfo, 0, 8);
      m_cachedTitanInfoValid = true;
      return true;
    }
    return false;
  }

  /** Returns the id. */
  public int getId() {
    ensureTitanInfoCached();
    return m_cachedTitanInfoValid ? (m_cachedTitanInfo[0] & 0xFF) : 0;
  }

  /** Returns the frequency. */
  public int getFrequency() {
    byte[] data = read(address(kReturnMotorFrequency));
    if (data == null) {
      return 0;
    }
    return (data[0] & 0xFF) | ((data[1] & 0xFF) << 8);
  }

  /** Returns the firmware version. */
  public String getFirmwareVersion() {
    if (!ensureTitanInfoCached()) {
      return "Firmware Version: (read failed)";
    }
    return "Firmware Version: ["
        + (m_cachedTitanInfo[1] & 0xFF)
        + "."
        + (m_cachedTitanInfo[2] & 0xFF)
        + "."
        + (m_cachedTitanInfo[3] & 0xFF)
        + "]";
  }

  /** Returns the hardware version. */
  public String getHardwareVersion() {
    if (!ensureTitanInfoCached()) {
      return "Hardware: (read failed)";
    }
    int type = m_cachedTitanInfo[4] & 0xFF;
    int rev = m_cachedTitanInfo[5] & 0xFF;
    if (type == 1) {
      return "Hardware: VMXPiTitan Quad, Version: " + rev;
    } else if (type == 2) {
      return "Hardware: VMXPiTitan Small, Version: " + rev;
    }
    return "Hardware: Type " + type + ", Rev " + rev + " (unknown type)";
  }

  /** Returns the controller temp. */
  public float getControllerTemp() {
    byte[] data = read(address(kMcuTemp));
    if (data == null) {
      return 0.0f;
    }
    return (data[0] & 0xFF) + ((data[1] & 0xFF) / 100.0f);
  }

  /** Returns the limit switch. */
  public boolean getLimitSwitch(int motor, int direction) {
    if (motor < 0 || motor >= 4) {
      return false;
    }
    byte[] data = read(address(kLimitSwitch));
    if (data == null) {
      return false;
    }
    int index = motor * 2 + (direction == 1 ? 1 : 0);
    return data[index] == 1;
  }

  /** Returns the limit switches fresh. */
  public boolean getLimitSwitchesFresh(
      boolean[] fwd, boolean[] rev, boolean[] isFresh, long[] outTimestampUs) {
    ReadResult result = readInternal(address(kLimitSwitch));
    if (result == null) {
      return false;
    }
    for (int i = 0; i < 4; i++) {
      fwd[i] = result.data[i * 2] == 1;
      rev[i] = result.data[i * 2 + 1] == 1;
    }
    isFresh[0] = result.fresh;
    if (outTimestampUs != null) {
      outTimestampUs[0] = result.timestampUs;
    }
    return true;
  }

  /** Returns the limit switches fresh. */
  public boolean getLimitSwitchesFresh(boolean[] fwd, boolean[] rev, boolean[] isFresh) {
    return getLimitSwitchesFresh(fwd, rev, isFresh, null);
  }

  /** Returns the rpm. */
  public float getRpm(int motor) {
    float[] out = new float[1];
    tryGetRpm(motor, out);
    return out[0];
  }

  /** Tries to read the rpm. */
  public boolean tryGetRpm(int motor, float[] outRpm) {
    if (outRpm == null) {
      return false;
    }
    outRpm[0] = 0.0f;
    int m = clampMotor(motor);
    byte[] data = read(address(kCanRpmBase + m));
    if (data == null) {
      return false;
    }
    outRpm[0] = unpackRpm(data);
    if (m_invertRpm[m]) {
      outRpm[0] = -outRpm[0];
    }
    return true;
  }

  /** Returns the rpm fresh. */
  public boolean getRpmFresh(int motor, float[] rpm, boolean[] isFresh, long[] outTimestampUs) {
    int m = clampMotor(motor);
    rpm[0] = 0.0f;
    ReadResult result = readInternal(address(kCanRpmBase + m));
    if (result == null) {
      return false;
    }
    rpm[0] = unpackRpm(result.data);
    if (m_invertRpm[m]) {
      rpm[0] = -rpm[0];
    }
    isFresh[0] = result.fresh;
    if (outTimestampUs != null) {
      outTimestampUs[0] = result.timestampUs;
    }
    return true;
  }

  private static float unpackRpm(byte[] data) {
    int raw =
        (data[0] & 0xFF)
            | ((data[1] & 0xFF) << 8)
            | ((data[2] & 0xFF) << 16)
            | ((data[3] & 0xFF) << 24);
    return raw / kRpmScale;
  }

  /** Returns the serial number. */
  public String getSerialNumber() {
    byte[] data1 = read(address(kReturnWord1));
    byte[] data2 = read(address(kReturnWord2));
    byte[] data3 = read(address(kReturnWord3));
    if (data1 == null || data2 == null || data3 == null) {
      return "";
    }
    return String.format("%08X-%08X-%08X", word(data1), word(data2), word(data3));
  }

  private static int word(byte[] data) {
    return (data[0] & 0xFF)
        | ((data[1] & 0xFF) << 8)
        | ((data[2] & 0xFF) << 16)
        | ((data[3] & 0xFF) << 24);
  }

  /** Returns the encoder distance. */
  public double getEncoderDistance(int motor) {
    if (motor < 0 || motor > 3) {
      return -1.0;
    }
    return getEncoderCount(motor) * m_distPerTickMotor[motor];
  }

  /** Returns the encoder count. */
  public int getEncoderCount(int motor) {
    if (motor < 0 || motor > 3) {
      return 0;
    }
    byte[] data = read(address(kEncoderBase + motor));
    if (data == null) {
      return 0;
    }
    int ticks = word(data);
    return m_invertEncoder[motor] ? -ticks : ticks;
  }

  /** Returns the encoder distance fresh. */
  public boolean getEncoderDistanceFresh(
      int motor, double[] distance, boolean[] isFresh, long[] outTimestampUs) {
    if (motor < 0 || motor > 3) {
      return false;
    }
    ReadResult result = readInternal(address(kEncoderBase + motor));
    if (result == null) {
      return false;
    }
    int count = word(result.data);
    if (m_invertEncoder[motor]) {
      count = -count;
    }
    distance[0] = count * m_distPerTickMotor[motor];
    isFresh[0] = result.fresh;
    if (outTimestampUs != null) {
      outTimestampUs[0] = result.timestampUs;
    }
    return true;
  }

  /** Configures the encoder. */
  public void configureEncoder(int motor, double cfg) {
    if (motor >= 0 && motor < 4) {
      m_distPerTickMotor[motor] = cfg;
    }
  }

  /** Resets the encoder. */
  public void resetEncoder(int motor) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    write(address(kResetEncoder), data, 0);
  }

  /** Returns the cypher angle. */
  public double getCypherAngle(int port) {
    if (port < 0 || port > 3) {
      return 0.0;
    }
    byte[] data = read(address(kCypherOutput));
    if (data == null) {
      return 0.0;
    }
    int index = port * 2;
    return ((data[index] & 0xFF) | ((data[index + 1] & 0xFF) << 8)) / 100.0;
  }

  /** Returns the cypher angles fresh. */
  public boolean getCypherAnglesFresh(double[] angles, boolean[] isFresh, long[] outTimestampUs) {
    ReadResult result = readInternal(address(kCypherOutput));
    if (result == null) {
      return false;
    }
    for (int i = 0; i < 4; i++) {
      angles[i] = ((result.data[i * 2] & 0xFF) | ((result.data[i * 2 + 1] & 0xFF) << 8)) / 100.0;
    }
    isFresh[0] = result.fresh;
    if (outTimestampUs != null) {
      outTimestampUs[0] = result.timestampUs;
    }
    return true;
  }

  /** Sets the speed. */
  public void setSpeed(int motor, double speedCfg) {
    if (motor < 0 || motor > 3) {
      return;
    }
    if (!Double.isFinite(speedCfg)) {
      speedCfg = 0.0;
    }
    if (m_invertMotor[motor]) {
      speedCfg = -speedCfg;
    }
    speedCfg = Math.max(-1.0, Math.min(speedCfg, 1.0));
    int duty = (int) (Math.abs(speedCfg) * 100.0);
    duty = Math.max(0, Math.min(duty, 100));
    m_lastDuty[motor] = (byte) duty;
    int inA;
    int inB;
    if (speedCfg == 0.0) {
      inA = 1;
      inB = 1;
    } else if (speedCfg > 0.0) {
      inA = 1;
      inB = 0;
    } else {
      inA = 0;
      inB = 1;
    }
    byte[] data = {(byte) motor, (byte) duty, (byte) inA, (byte) inB, 0, 0, 0, 0};
    write(address(kSetMotorSpeed), data, 0);
  }

  /** Sets the speed all. */
  public void setSpeedAll(double duty) {
    for (int m = 0; m < 4; m++) {
      setSpeed(m, duty);
    }
  }

  /** Performs the invert motor direction operation. */
  public void invertMotorDirection(int motor) {
    if (motor >= 0 && motor < 4) {
      m_invertMotor[motor] = true;
    }
  }

  /** Performs the invert motor rpm operation. */
  public void invertMotorRpm(int motor) {
    if (motor >= 0 && motor < 4) {
      m_invertRpm[motor] = true;
    }
  }

  /** Performs the invert encoder direction operation. */
  public void invertEncoderDirection(int motor) {
    if (motor >= 0 && motor < 4) {
      m_invertEncoder[motor] = true;
    }
  }

  /** Performs the invert motor operation. */
  public void invertMotor(int motor) {
    invertMotorDirection(motor);
    invertMotorRpm(motor);
    invertEncoderDirection(motor);
  }

  /** Sets the target velocity. */
  public void setTargetVelocity(int motor, float velocityRpm) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    float scaled = Float.isFinite(velocityRpm) ? velocityRpm * kRpmScale : 0.0f;
    scaled = Math.max((float) Integer.MIN_VALUE, Math.min(scaled, (float) Integer.MAX_VALUE));
    int rpm32 = Math.round(scaled);
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) (rpm32 & 0xFF);
    data[2] = (byte) ((rpm32 >> 8) & 0xFF);
    data[3] = (byte) ((rpm32 >> 16) & 0xFF);
    data[4] = (byte) ((rpm32 >> 24) & 0xFF);
    write(address(kSetTargetVelocity), data, 0);
  }

  /** Returns the target rpm. */
  public float getTargetRpm(int motor) {
    float[] out = new float[1];
    tryGetTargetRpm(motor, out);
    return out[0];
  }

  /** Tries to read the target rpm. */
  public boolean tryGetTargetRpm(int motor, float[] outRpm) {
    if (outRpm == null || motor < 0 || motor > 3) {
      return false;
    }
    outRpm[0] = 0.0f;
    byte[] data = read(address(kTargetRpmBase + motor));
    if (data == null) {
      return false;
    }
    outRpm[0] = unpackRpm(data);
    return true;
  }

  /** Tries to read the target rpm from all. */
  public boolean tryGetTargetRpmFromAll(float[] targetRpm) {
    if (targetRpm == null || targetRpm.length < 4) {
      return false;
    }
    boolean ok = true;
    for (int m = 0; m < 4; m++) {
      float[] value = new float[1];
      if (tryGetTargetRpm(m, value)) {
        targetRpm[m] = value[0];
      } else {
        ok = false;
      }
    }
    return ok;
  }

  /** Sets the target distance. */
  public void setTargetDistance(int motor, int distanceCounts) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) (distanceCounts & 0xFF);
    data[2] = (byte) ((distanceCounts >> 8) & 0xFF);
    data[3] = (byte) ((distanceCounts >> 16) & 0xFF);
    write(address(kSetTargetDistance), data, 0);
  }

  /** Sets the target angle. */
  public void setTargetAngle(int motor, double angleDeg) {
    if (motor < 0 || motor >= 4 || !Double.isFinite(angleDeg)) {
      return;
    }
    angleDeg = Math.max(m_angleLimitMin[motor], Math.min(angleDeg, m_angleLimitMax[motor]));
    int angleX100 = (int) (angleDeg * 100.0);
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) (angleX100 & 0xFF);
    data[2] = (byte) ((angleX100 >> 8) & 0xFF);
    write(address(kSetTargetAngle), data, 0);
  }

  /** Sets the position hold. */
  public void setPositionHold(int motor, boolean hold) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) (hold ? 1 : 0);
    write(address(kSetPositionHold), data, 0);
  }

  /** Sets the encoder resolution. */
  public void setEncoderResolution(int channel, int cpr) {
    if (channel < 0 || channel >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) channel;
    data[1] = (byte) (cpr & 0xFF);
    data[2] = (byte) ((cpr >> 8) & 0xFF);
    write(address(kSetEncoderResolution), data, 0);
  }

  /** Sets the current limit. */
  public void setCurrentLimit(int channel, float limitAmps) {
    if (channel < 0 || channel >= 4) {
      return;
    }
    limitAmps = Math.max(0.0f, limitAmps);
    int limitX100 = (int) (limitAmps * 100.0f);
    byte[] data = new byte[8];
    data[0] = (byte) channel;
    data[1] = (byte) (limitX100 & 0xFF);
    data[2] = (byte) ((limitX100 >> 8) & 0xFF);
    write(address(kSetCurrentLimit), data, 0);
  }

  /** Sets the current limit mode. */
  public void setCurrentLimitMode(int channel, int mode) {
    if (channel < 0 || channel >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) channel;
    data[1] = (byte) (mode != 0 ? 1 : 0);
    write(address(kSetCurrentLimitMode), data, 0);
  }

  /** Sets the motor stop mode. */
  public void setMotorStopMode(int mode) {
    byte[] data = new byte[8];
    data[0] = (byte) mode;
    write(address(kSetMotorStopMode), data, 0);
  }

  /** Sets the pid type. */
  public void setPidType(int type) {
    if (type < kPidTypeOff || type > kPidTypeMax) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) kPidTypeBroadcast;
    data[1] = (byte) type;
    data[2] = (byte) kPidTypePayloadSig;
    write(address(kSetPidType), data, 0);
  }

  /** Sets the motor pid type. */
  public void setMotorPidType(int motor, int type) {
    if (motor < 0 || motor >= 4 || type < kPidTypeOff || type > kPidTypeMax) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) type;
    data[2] = (byte) kPidTypePayloadSig;
    write(address(kSetPidType), data, 0);
  }

  /** Performs the autotune all operation. */
  public void autotuneAll() {
    write(address(kAutotuneAll), new byte[8], 0);
  }

  /** Performs the autotune motor operation. */
  public void autotuneMotor(int motor) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    write(address(kAutotuneMotor), data, 0);
  }

  /** Sets the sensitivity. */
  public void setSensitivity(int motor, int sensitivity) {
    if (motor < 0 || motor >= 4 || sensitivity < 0 || sensitivity > 10) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) sensitivity;
    write(address(kSetSensitivity), data, 0);
  }

  /** Sets the can sensor os delay. */
  public void setCanSensorOsDelay(int periodMs) {
    int period = Math.max(5, Math.min(periodMs, 0xFFFF));
    byte[] data = new byte[8];
    data[0] = (byte) (period & 0xFF);
    data[1] = (byte) ((period >> 8) & 0xFF);
    write(address(kSetCanSensorOsDelay), data, 0);
  }

  /** Disables the motor. */
  public void disableMotor(int motor) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    write(address(kDisableMotor), data, 0);
  }

  /** Sets the angle limits. */
  public void setAngleLimits(int motor, double minAngleDeg, double maxAngleDeg) {
    if (motor < 0 || motor >= 4) {
      return;
    }
    double min = Math.max(0.0, Math.min(minAngleDeg, 360.0));
    double max = Math.max(0.0, Math.min(maxAngleDeg, 360.0));
    if (min > max) {
      double temp = min;
      min = max;
      max = temp;
    }
    m_angleLimitMin[motor] = min;
    m_angleLimitMax[motor] = max;
    int minX100 = (int) (min * 100.0);
    byte[] data = new byte[8];
    data[0] = (byte) motor;
    data[1] = (byte) (minX100 & 0xFF);
    data[2] = (byte) ((minX100 >> 8) & 0xFF);
    int maxX100 = (int) (max * 100.0);
    data[3] = (byte) (maxX100 & 0xFF);
    data[4] = (byte) ((maxX100 >> 8) & 0xFF);
    write(address(kSetAngleLimits), data, 0);
  }

  /** Returns the angle limits. */
  public void getAngleLimits(int motor, double[] minMax) {
    if (motor < 0 || motor >= 4 || minMax == null || minMax.length < 2) {
      return;
    }
    minMax[0] = m_angleLimitMin[motor];
    minMax[1] = m_angleLimitMax[motor];
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    // The CAN receive stream is shared process-wide by VMXPiRuntime.
  }
}
