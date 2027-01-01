// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.can;

import com.studica.vmx.VMXCAN;
import com.studica.vmx.VMXCANMessage;
import com.studica.vmx.VMXCANTimestampedMessage;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;
import java.math.BigInteger;

/** VMXPiNavx3 driver for the NavX3 IMU over CAN. */
public class VMXPiNavx3 implements AutoCloseable {
  private static final long NAVX3_BASE = 0x040C0000L;
  private static final int NAVX3_OFFSET = 0x40;

  /* API indices for GetAddress(). Requests and their replies use separate IDs. */
  private static final int NAVX3_API_SET_ODR_HZ = 3;
  private static final int NAVX3_API_YAW = 5;
  private static final int NAVX3_API_QUAT6D = 6;
  private static final int NAVX3_API_QUAT9D = 7;
  private static final int NAVX3_API_ALGO_STATES = 8;
  private static final int NAVX3_API_PITCH_ROLL = 9;
  private static final int NAVX3_API_ANGULAR_VELOCITY = 10;
  private static final int NAVX3_API_LINEAR_ACCEL = 11;
  private static final int NAVX3_API_COMPASS = 12;
  private static final int NAVX3_API_ANGLE = 13;
  private static final int NAVX3_API_SENSOR_UID1 = 14;
  private static final int NAVX3_API_SENSOR_UID2 = 15;
  private static final int NAVX3_API_IMU_SELF_TEST = 17;
  private static final int NAVX3_API_TEMPERATURE = 18;
  private static final int NAVX3_API_SENSOR_UID1_RESP = 19;
  private static final int NAVX3_API_SENSOR_UID2_RESP = 20;
  private static final int NAVX3_API_SET_ODR_HZ_RESP = 24;
  private static final int NAVX3_API_IMU_SELF_TEST_RESP = 27;
  private static final int NAVX3_API_FW_VERSION = 28;
  private static final int NAVX3_API_FW_VERSION_RESP = 29;
  private static final int NAVX3_API_RESET_YAW = 30;
  private static final int NAVX3_API_RESET_YAW_RESP = 31;
  private static final int NAVX3_API_YAW_MODE = 34;
  private static final int NAVX3_API_YAW_MODE_RESP = 35;

  /* Message groups, as bits of VMXPiNavx3Data::valid_mask. */
  public static final int NAVX3_MSG_YAW = 1 << 0;
  public static final int NAVX3_MSG_PITCH_ROLL = 1 << 1;
  public static final int NAVX3_MSG_ANGLE = 1 << 2;
  public static final int NAVX3_MSG_QUAT6D = 1 << 3;
  public static final int NAVX3_MSG_QUAT9D = 1 << 4;
  public static final int NAVX3_MSG_ANGULAR_VELOCITY = 1 << 5;
  public static final int NAVX3_MSG_LINEAR_ACCEL = 1 << 6;
  public static final int NAVX3_MSG_COMPASS = 1 << 7;
  public static final int NAVX3_MSG_ALGO_STATES = 1 << 8;
  public static final int NAVX3_MSG_TEMPERATURE = 1 << 9;

  /** Command results: 0 is success, positive is the device's error status. */
  public static final int NAVX3_OK = 0;

  public static final int NAVX3_TIMEOUT = -1;

  private static final long K_QUAT_SCALE = 32767L;
  private static final double K_ANGLE_SCALE = 32767.0;
  private static final double K_GYRO_SCALE = 32767.0 / (4000.0 * Math.PI / 180.0);
  private static final double K_ACCEL_SCALE = 32767.0 / (32.0 * 9.80665);
  private static final double K_MAG_SCALE = 32767.0 / 800.0;
  private static final double K_TEMP_SCALE = 32767.0 / 100.0;
  private static final double K_GYRO_BIAS_SCALE_8 = 127.0 / 0.5;

  private static final int K_REPLY_TIMEOUT_MS = 200;
  private static final int K_SELF_TEST_TIMEOUT_MS = 5000;

  // Streaming groups, in NAVX3_MSG_* bit order.
  private static final int[] K_DATA_APIS = {
    NAVX3_API_YAW,
    NAVX3_API_PITCH_ROLL,
    NAVX3_API_ANGLE,
    NAVX3_API_QUAT6D,
    NAVX3_API_QUAT9D,
    NAVX3_API_ANGULAR_VELOCITY,
    NAVX3_API_LINEAR_ACCEL,
    NAVX3_API_COMPASS,
    NAVX3_API_ALGO_STATES,
    NAVX3_API_TEMPERATURE
  };

  /** One NavX3 sample. Angles in degrees; quaternions w, x, y, z. */
  @SuppressWarnings("MemberName")
  public static class VMXPiNavx3Data {
    /** NAVX3_MSG_* bits whose fields are fresh. */
    public int validMask;

    public double yawDeg;
    public double pitchDeg;
    public double rollDeg;

    /** Continuous (unwrapped) yaw. */
    public double angleDeg;

    /** 6-axis quaternion (no magnetometer). */
    public final double[] quat6 = {1.0, 0.0, 0.0, 0.0};

    /** 9-axis quaternion (with magnetometer). */
    public final double[] quat9 = {1.0, 0.0, 0.0, 0.0};

    public final double[] angularVelRadPerSec = {0.0, 0.0, 0.0};
    public final double[] linearAccelMps2 = {0.0, 0.0, 0.0};

    /** Magnetic field x, y, z, then magnitude, in microtesla. */
    public final double[] magMicroTesla = {0.0, 0.0, 0.0, 0.0};

    public final double[] gyroBias = {0.0, 0.0, 0.0};
    public boolean atRest;
    public boolean magUndisturbed;
    public double temperatureC;
  }

  private final int m_canID;
  private final VMXPi m_vmx;
  private boolean m_open;

  private final VMXPiNavx3Data m_sample = new VMXPiNavx3Data();
  private final long[] m_stamps = new long[10];

  /**
   * Creates a new VMXPiNavx3.
   *
   * @param canID Device CAN ID (0..63), must match the device's setting.
   */
  public VMXPiNavx3(int canID) {
    m_canID = canID;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (m_vmx != null && m_vmx.IsOpen() && canID >= 0 && canID <= 63) {
      m_open = true;
    }
  }

  /** CAN address for this device: NAVX3_BASE + NAVX3_OFFSET * index + canID. */
  public long getAddress(int index) {
    return getAddressForCanID(m_canID, index);
  }

  /** CAN address for any canID (for scanning). */
  public static long getAddressForCanID(int canID, int index) {
    return NAVX3_BASE + (long) NAVX3_OFFSET * index + canID;
  }

  /** False if the CAN receive stream couldn't be opened. */
  public boolean isOpen() {
    return m_open;
  }

  /** Returns the can id. */
  public int getCanID() {
    return m_canID;
  }

  /**
   * Takes in every frame that arrived since the last call and copies the latest sample. A group
   * counts as valid if it arrived within maxAgeMs.
   *
   * @param out output data object
   * @param maxAgeMs maximum age in milliseconds
   * @return false if no group is valid
   */
  public boolean read(VMXPiNavx3Data out, long maxAgeMs) {
    if (!m_open) {
      return false;
    }
    long now = VMXPiRuntime.getTimestampBaseTime();
    for (int i = 0; i < K_DATA_APIS.length; i++) {
      byte[] d = new byte[8];
      int n = readNew((int) getAddress(K_DATA_APIS[i]), d, d.length);
      if (n > 0) {
        decode(K_DATA_APIS[i], d, n, m_sample);
        m_stamps[i] = now;
      }
    }
    out.validMask = 0;
    System.arraycopy(m_sample.quat6, 0, out.quat6, 0, 4);
    System.arraycopy(m_sample.quat9, 0, out.quat9, 0, 4);
    System.arraycopy(m_sample.angularVelRadPerSec, 0, out.angularVelRadPerSec, 0, 3);
    System.arraycopy(m_sample.linearAccelMps2, 0, out.linearAccelMps2, 0, 3);
    System.arraycopy(m_sample.magMicroTesla, 0, out.magMicroTesla, 0, 4);
    System.arraycopy(m_sample.gyroBias, 0, out.gyroBias, 0, 3);
    out.yawDeg = m_sample.yawDeg;
    out.pitchDeg = m_sample.pitchDeg;
    out.rollDeg = m_sample.rollDeg;
    out.angleDeg = m_sample.angleDeg;
    out.atRest = m_sample.atRest;
    out.magUndisturbed = m_sample.magUndisturbed;
    out.temperatureC = m_sample.temperatureC;
    for (int i = 0; i < K_DATA_APIS.length; i++) {
      if (m_stamps[i] != 0L && now - m_stamps[i] <= maxAgeMs) {
        out.validMask |= 1 << i;
      }
    }
    return out.validMask != 0;
  }

  /*
   * Commands. Each waits for the reply and returns NAVX3_OK, the device's
   * error status, or NAVX3_TIMEOUT. Settings only change RAM.
   */

  public int resetYaw() {
    byte[] empty = {0};
    return command(NAVX3_API_RESET_YAW, empty, NAVX3_API_RESET_YAW_RESP);
  }

  /** Output data rate, 1-200 Hz. */
  public int setOutputRate(int hz) {
    byte[] payload = {(byte) (hz & 0xFF), (byte) (hz >> 8)};
    return command(NAVX3_API_SET_ODR_HZ, payload, NAVX3_API_SET_ODR_HZ_RESP);
  }

  /** 6 (gyro and accelerometer) or 9 (with magnetometer) axes for yaw. */
  public int setYawAxes(int axes) {
    byte[] payload = {(byte) axes};
    return command(NAVX3_API_YAW_MODE, payload, NAVX3_API_YAW_MODE_RESP);
  }

  /**
   * Get firmware version.
   *
   * @param version output array of length 3; receives [major, minor, patch]
   * @return NAVX3_OK or NAVX3_TIMEOUT
   */
  public int getFirmwareVersion(int[] version) {
    if (version == null || version.length < 3) {
      return NAVX3_TIMEOUT;
    }
    byte[] empty = {0};
    byte[] reply = new byte[8];
    if (request(
            NAVX3_API_FW_VERSION,
            empty,
            empty.length,
            NAVX3_API_FW_VERSION_RESP,
            reply,
            K_REPLY_TIMEOUT_MS)
        < 3) {
      return NAVX3_TIMEOUT;
    }
    version[0] = reply[0] & 0xFF;
    version[1] = reply[1] & 0xFF;
    version[2] = reply[2] & 0xFF;
    return NAVX3_OK;
  }

  /**
   * Get sensor UUID.
   *
   * @param uuid output array of length 3; receives the UUID
   * @return NAVX3_OK or NAVX3_TIMEOUT
   */
  public int getSensorUuid(int[] uuid) {
    if (uuid == null || uuid.length < 3) {
      return NAVX3_TIMEOUT;
    }
    byte[] empty = {0};
    byte[] first = new byte[8];
    byte[] second = new byte[8];
    if (request(
                NAVX3_API_SENSOR_UID1,
                empty,
                empty.length,
                NAVX3_API_SENSOR_UID1_RESP,
                first,
                K_REPLY_TIMEOUT_MS)
            < 8
        || request(
                NAVX3_API_SENSOR_UID2,
                empty,
                empty.length,
                NAVX3_API_SENSOR_UID2_RESP,
                second,
                K_REPLY_TIMEOUT_MS)
            < 4) {
      return NAVX3_TIMEOUT;
    }
    uuid[0] = u32(first, 0);
    uuid[1] = u32(first, 4);
    uuid[2] = u32(second, 0);
    return NAVX3_OK;
  }

  /**
   * Runs the IMU self test (~3.5 s, no data meanwhile). results: 8 codes.
   *
   * @param results output array of length 8; receives the self-test codes
   * @return NAVX3_OK or NAVX3_TIMEOUT
   */
  public int selfTest(int[] results) {
    if (results == null || results.length < 8) {
      return NAVX3_TIMEOUT;
    }
    byte[] empty = {0};
    byte[] reply = new byte[8];
    if (request(
            NAVX3_API_IMU_SELF_TEST,
            empty,
            empty.length,
            NAVX3_API_IMU_SELF_TEST_RESP,
            reply,
            K_SELF_TEST_TIMEOUT_MS)
        < 8) {
      return NAVX3_TIMEOUT;
    }
    System.arraycopy(reply, 0, results, 0, 8);
    return NAVX3_OK;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    // Shared receive stream is owned by VMXPiRuntime; do not close it.
  }

  // ============================ private ============================

  private static short i16(byte[] d, int at) {
    return (short) ((d[at] & 0xFF) | ((d[at + 1] & 0xFF) << 8));
  }

  private static int u16(byte[] d, int at) {
    return (d[at] & 0xFF) | ((d[at + 1] & 0xFF) << 8);
  }

  private static int u32(byte[] d, int at) {
    return (d[at] & 0xFF)
        | ((d[at + 1] & 0xFF) << 8)
        | ((d[at + 2] & 0xFF) << 16)
        | ((d[at + 3] & 0xFF) << 24);
  }

  /** Angles are sent as a signed whole part plus an unsigned fraction. */
  private static double angle(byte[] d, int at) {
    return i16(d, at) + u16(d, at + 2) / K_ANGLE_SCALE;
  }

  private static void vector(byte[] d, double scale, double[] out, int n) {
    for (int i = 0; i < n; i++) {
      out[i] = i16(d, 2 * i) / scale;
    }
  }

  /** Decodes one streaming frame into m_sample. Returns false if it is too short. */
  private static boolean decode(int api, byte[] d, int len, VMXPiNavx3Data s) {
    switch (api) {
      case NAVX3_API_YAW:
        if (len < 4) {
          return false;
        }
        s.yawDeg = angle(d, 0);
        return true;
      case NAVX3_API_PITCH_ROLL:
        if (len < 8) {
          return false;
        }
        s.pitchDeg = angle(d, 0);
        s.rollDeg = angle(d, 4);
        return true;
      case NAVX3_API_ANGLE:
        if (len < 4) {
          return false;
        }
        s.angleDeg = angle(d, 0);
        return true;
      case NAVX3_API_QUAT6D:
        if (len < 8) {
          return false;
        }
        vector(d, K_QUAT_SCALE, s.quat6, 4);
        return true;
      case NAVX3_API_QUAT9D:
        if (len < 8) {
          return false;
        }
        vector(d, K_QUAT_SCALE, s.quat9, 4);
        return true;
      case NAVX3_API_ANGULAR_VELOCITY:
        if (len < 6) {
          return false;
        }
        vector(d, K_GYRO_SCALE, s.angularVelRadPerSec, 3);
        return true;
      case NAVX3_API_LINEAR_ACCEL:
        if (len < 6) {
          return false;
        }
        vector(d, K_ACCEL_SCALE, s.linearAccelMps2, 3);
        return true;
      case NAVX3_API_COMPASS:
        if (len < 8) {
          return false;
        }
        vector(d, K_MAG_SCALE, s.magMicroTesla, 4);
        return true;
      case NAVX3_API_ALGO_STATES:
        if (len < 8) {
          return false;
        }
        for (int i = 0; i < 3; i++) {
          s.gyroBias[i] = d[i] / K_GYRO_BIAS_SCALE_8;
        }
        s.atRest = (d[3] & 0x01) != 0;
        // The firmware sends a "magnetic disturbance detected" flag.
        s.magUndisturbed = (d[3] & 0x02) == 0;
        return true;
      case NAVX3_API_TEMPERATURE:
        if (len < 2) {
          return false;
        }
        s.temperatureC = i16(d, 0) / K_TEMP_SCALE;
        return true;
      default:
        return false;
    }
  }

  private int readNew(int address, byte[] data, int maxLen) {
    return readBlackboard(address, data, maxLen, true);
  }

  private int readBlackboard(int address, byte[] data, int maxLen, boolean alreadyRetrieved) {
    synchronized (VMXPiRuntime.getLock()) {
      if (!m_open || data == null || maxLen == 0) {
        return 0;
      }
      long stream = VMXPiRuntime.getCANReceiveStream();
      if (stream == 0) {
        return 0;
      }
      VMXCAN can = m_vmx.getCAN();
      VMXCANTimestampedMessage message = new VMXCANTimestampedMessage();
      try {
        BigInteger[] sysTimestamp = new BigInteger[1];
        boolean[] already = new boolean[1];
        already[0] = alreadyRetrieved;
        int[] error = new int[1];
        long extId = Integer.toUnsignedLong(address) | 0x80000000L;
        if (!can.GetBlackboardEntry(
                stream, Integer.toUnsignedLong(address), message, sysTimestamp, already, error)
            && !can.GetBlackboardEntry(stream, extId, message, sysTimestamp, already, error)) {
          return 0;
        }
        if (already[0]) {
          return 0;
        }
        int n = Short.toUnsignedInt(message.getDataSize());
        if (n <= 0 || n > 8) {
          n = 8;
        }
        int copyLen = Math.min(maxLen, n);
        System.arraycopy(message.getData(), 0, data, 0, copyLen);
        return copyLen;
      } finally {
        message.delete();
      }
    }
  }

  private boolean write(int address, byte[] data, int len) {
    if (!m_open || data == null || len == 0 || len > 8) {
      return false;
    }
    send(Integer.toUnsignedLong(address), data, len, 0);
    return true;
  }

  /** Sends a request and waits for the reply. Returns reply bytes, 0 on timeout. */
  private int request(
      int api, byte[] payload, int len, int replyApi, byte[] reply, long timeoutMs) {
    long replyId = getAddress(replyApi);
    byte[] stale = new byte[8];
    readBlackboard((int) replyId, stale, stale.length, true); // drop a stale reply

    if (!write((int) getAddress(api), payload, len)) {
      return 0;
    }

    long deadline = VMXPiRuntime.getTimestampBaseTime() + timeoutMs;
    while (VMXPiRuntime.getTimestampBaseTime() < deadline) {
      int n = readBlackboard((int) replyId, reply, 8, true);
      if (n > 0) {
        return n;
      }
      try {
        Thread.sleep(1);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        return 0;
      }
    }
    return 0;
  }

  private int command(int api, byte[] payload, int replyApi) {
    byte[] reply = new byte[8];
    if (request(api, payload, payload.length, replyApi, reply, K_REPLY_TIMEOUT_MS) < 1) {
      return NAVX3_TIMEOUT;
    }
    return reply[0]; // status byte, 0 = success
  }

  private void send(long messageId, byte[] data, int length, int periodMs) {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      int size = Math.max(0, Math.min(length, 8));
      byte[] payload = new byte[8];
      if (data != null && size > 0) {
        System.arraycopy(data, 0, payload, 0, size);
      }
      VMXCANMessage message = new VMXCANMessage();
      try {
        message.setMessageID(messageId);
        message.setData(payload);
        message.setDataSize((short) size);
        int[] error = new int[1];
        if (!m_vmx.getCAN().SendMessage(message, periodMs, error)) {
          VMXPiRuntime.logError("VMXPiNavx3 SendMessage", error[0]);
        }
      } finally {
        message.delete();
      }
    }
  }
}
