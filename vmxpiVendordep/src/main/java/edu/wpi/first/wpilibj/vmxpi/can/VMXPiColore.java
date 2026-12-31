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

/** VMXPiColore driver for the VMXPiColore color sensor board over CAN. */
public class VMXPiColore implements AutoCloseable {
  private static final long COLORE_BASE = 0x0D0C0000L;
  private static final int COLORE_OFFSET = 0x40;

  /* API indices for GetAddress(). */
  private static final int COLORE_API_COLOR = 0x01;
  private static final int COLORE_API_CONFIG_ACK = 0x05;
  private static final int COLORE_CMD_SET_MEASMODE = 0x12;
  private static final int COLORE_CMD_SET_COLOR_FORMAT = 0x13;
  private static final int COLORE_CMD_SET_SAMPLE_TIME = 0x14;
  private static final int COLORE_CMD_SET_BRIGHTNESS = 0x15;
  private static final int COLORE_CMD_SET_USB_OVERRIDE = 0x16;
  private static final int COLORE_CMD_SET_STATUS_LED = 0x17;
  // COLORE_CMD_SET_CAN_ID (0x18) is never sent: the device saves it to EEPROM.
  private static final int COLORE_CMD_SET_Z_MM = 0x19;
  private static final int COLORE_CMD_GET_CONFIG = 0x1A;

  private static final int COLORE_ACK_OK = 0x00;
  public static final int COLORE_ACK_ERR_LEN = 0x01;
  public static final int COLORE_ACK_ERR_ARG = 0x02;
  public static final int COLORE_ACK_ERR_EE = 0x03;

  /* GetConfig() items. */
  public static final int COLORE_CONFIG_COLOR_FORMAT = 1;
  public static final int COLORE_CONFIG_SAMPLE_TIME = 2;
  public static final int COLORE_CONFIG_MEASURE_MODE = 3;
  public static final int COLORE_CONFIG_BRIGHTNESS = 4;
  public static final int COLORE_CONFIG_USB_OVERRIDE = 5;
  public static final int COLORE_CONFIG_STATUS_LED = 6;
  public static final int COLORE_CONFIG_CAN_ID = 7;
  public static final int COLORE_CONFIG_FIRMWARE_VERSION = 8;

  /** Values match the firmware COLORFORMAT codes. */
  public enum ColorFormat {
    RGB(0),
    RAW(1),
    SRGB(2),
    HEX(3),
    XYZ(4);

    private final int m_value;

    ColorFormat(int value) {
      m_value = value;
    }

    /** Performs the value operation. */
    public int value() {
      return m_value;
    }
  }

  private final int m_canID;
  private final VMXPi m_vmx;

  /**
   * Creates a new VMXPiColore.
   *
   * @param canID Device CAN ID (0..63), must match the device's CANID setting.
   */
  public VMXPiColore(int canID) {
    m_canID = canID;
    m_vmx = VMXPiRuntime.getVMXPi();
  }

  /** CAN extended ID: COLORE_BASE + COLORE_OFFSET * index + canID. */
  public long getAddress(int index) {
    return getAddressForCanID(m_canID, index);
  }

  /** CAN address for any canID (for scanning). */
  public static long getAddressForCanID(int canID, int index) {
    return COLORE_BASE + (long) COLORE_OFFSET * index + canID;
  }

  /**
   * False if the VMXPi is not open (no data or ACKs possible).
   *
   * @return true if the VMXPi is open
   */
  public boolean isCanReceiveStreamOpen() {
    return m_vmx != null && m_vmx.IsOpen();
  }

  /** Returns the can id. */
  public int getCanID() {
    return m_canID;
  }

  /**
   * Latest XYZ reading, if one arrived within maxAgeMs.
   *
   * @param seqOut output array of length 1; receives the sequence number
   * @param xOut output array of length 1; receives X in CIE XYZ units
   * @param yOut output array of length 1; receives Y in CIE XYZ units
   * @param zOut output array of length 1; receives Z in CIE XYZ units
   * @param maxAgeMs maximum age of the reading in milliseconds
   * @return false if no reading is that recent
   */
  public boolean readXyz(int[] seqOut, float[] xOut, float[] yOut, float[] zOut, long maxAgeMs) {
    if (m_vmx == null || !m_vmx.IsOpen()) {
      return false;
    }
    long now = VMXPiRuntime.getTimestampBaseTime();
    byte[] buf = new byte[8];
    int n = readNew((int) getAddress(COLORE_API_COLOR), buf, buf.length);
    if (n == 8) {
      System.arraycopy(buf, 0, m_lastXyz, 0, 8);
      m_lastXyzTime = now;
      m_haveXyz = true;
    }
    if (!m_haveXyz || now - m_lastXyzTime > maxAgeMs) {
      return false;
    }
    seqOut[0] = (m_lastXyz[0] & 0xFF) | ((m_lastXyz[1] & 0xFF) << 8);
    xOut[0] = (short) ((m_lastXyz[2] & 0xFF) | ((m_lastXyz[3] & 0xFF) << 8)) / 10000.0f;
    yOut[0] = (short) ((m_lastXyz[4] & 0xFF) | ((m_lastXyz[5] & 0xFF) << 8)) / 10000.0f;
    zOut[0] = (short) ((m_lastXyz[6] & 0xFF) | ((m_lastXyz[7] & 0xFF) << 8)) / 10000.0f;
    return true;
  }

  /**
   * Each command waits for the device's ACK and returns true only on COLORE_ACK_OK.
   *
   * @param ackValue optional output array of length 1; receives the ACK's value
   * @return true only on COLORE_ACK_OK
   */
  public boolean setMeasureModeOff(long[] ackValue) {
    byte[] p = {0};
    return sendCmdWithAck(COLORE_CMD_SET_MEASMODE, p, ackValue);
  }

  /** Fixed mode: the target is zUserMm millimetres away. */
  public boolean setMeasureModeFixed(float zUserMm, long[] ackValue) {
    byte[] p = new byte[6];
    p[0] = 2;
    int bits = Float.floatToRawIntBits(zUserMm);
    p[2] = (byte) (bits & 0xFF);
    p[3] = (byte) ((bits >> 8) & 0xFF);
    p[4] = (byte) ((bits >> 16) & 0xFF);
    p[5] = (byte) ((bits >> 24) & 0xFF);
    return sendCmdWithAck(COLORE_CMD_SET_MEASMODE, p, ackValue);
  }

  /** Sets the color format. */
  public boolean setColorFormat(ColorFormat fmt, long[] ackValue) {
    byte[] p = {(byte) fmt.value()};
    return sendCmdWithAck(COLORE_CMD_SET_COLOR_FORMAT, p, ackValue);
  }

  /** Sets the sample time ms. */
  public boolean setSampleTimeMs(int ms, long[] ackValue) {
    byte[] p = {(byte) (ms & 0xFF), (byte) ((ms >> 8) & 0xFF)};
    return sendCmdWithAck(COLORE_CMD_SET_SAMPLE_TIME, p, ackValue);
  }

  /** Sets the brightness. */
  public boolean setBrightness(int percent, long[] ackValue) {
    byte[] p = {(byte) percent};
    return sendCmdWithAck(COLORE_CMD_SET_BRIGHTNESS, p, ackValue);
  }

  /** Sets the usb override. */
  public boolean setUsbOverride(boolean enable, long[] ackValue) {
    byte[] p = {(byte) (enable ? 1 : 0)};
    return sendCmdWithAck(COLORE_CMD_SET_USB_OVERRIDE, p, ackValue);
  }

  /** Sets the status led. */
  public boolean setStatusLed(boolean enable, int brightness, long[] ackValue) {
    byte[] p = {(byte) (enable ? 1 : 0), (byte) brightness};
    return sendCmdWithAck(COLORE_CMD_SET_STATUS_LED, p, ackValue);
  }

  /** Sets the zmm. */
  public boolean setZmm(float zUserMm, long[] ackValue) {
    int bits = Float.floatToRawIntBits(zUserMm);
    byte[] p = {
      (byte) (bits & 0xFF),
      (byte) ((bits >> 8) & 0xFF),
      (byte) ((bits >> 16) & 0xFF),
      (byte) ((bits >> 24) & 0xFF)
    };
    return sendCmdWithAck(COLORE_CMD_SET_Z_MM, p, ackValue);
  }

  /**
   * Reads one COLORE_CONFIG_* item.
   *
   * @param item config item to read
   * @param valueOut output array of length 1; receives the config value
   * @return true on success
   */
  public boolean getConfig(int item, long[] valueOut) {
    byte[] p = {(byte) item};
    return sendCmdWithAck(COLORE_CMD_GET_CONFIG, p, valueOut);
  }

  /** Raw write (Classic CAN: up to 8 bytes). */
  public boolean write(int address, byte[] data, int periodMs) {
    if (m_vmx == null || !m_vmx.IsOpen() || data == null || data.length == 0 || data.length > 8) {
      return false;
    }
    send(Integer.toUnsignedLong(address), data, data.length, periodMs);
    return true;
  }

  /**
   * Read latest frame for address from blackboard.
   *
   * @return bytes copied, 0 on failure
   */
  public int read(int address, byte[] data, int maxLen) {
    return readBlackboard(Integer.toUnsignedLong(address), data, maxLen, false);
  }

  /** Diagnostic: read up to maxMessages from receive stream and print ID + data. */
  public void dumpReceiveStream(int maxMessages) {
    // No-op on Java side: the shared receive stream is managed by VMXPiRuntime.
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    // Shared receive stream is owned by VMXPiRuntime; do not close it.
  }

  // ============================ private ============================

  private static final int COLORE_ACK_TIMEOUT_MS = 200;

  private boolean m_haveXyz;
  private final byte[] m_lastXyz = new byte[8];
  private long m_lastXyzTime;

  private boolean sendCmdWithAck(int cmdByte, byte[] payload, long[] ackValue) {
    if (m_vmx == null || !m_vmx.IsOpen() || payload == null || payload.length > 8) {
      return false;
    }
    long ackId = getAddress(COLORE_API_CONFIG_ACK);
    byte[] ack = new byte[8];
    // Drop a stale ACK so it isn't taken for the answer.
    readBlackboard(ackId, ack, ack.length, true);

    send(getAddress(cmdByte), payload, payload.length, 0);

    long deadline = VMXPiRuntime.getTimestampBaseTime() + COLORE_ACK_TIMEOUT_MS;
    while (VMXPiRuntime.getTimestampBaseTime() < deadline) {
      int n = readBlackboard(ackId, ack, ack.length, true);
      if (n >= 6 && ack[0] == cmdByte) {
        if (ackValue != null) {
          ackValue[0] =
              (ack[2] & 0xFFL)
                  | ((long) (ack[3] & 0xFF) << 8)
                  | ((long) (ack[4] & 0xFF) << 16)
                  | ((long) (ack[5] & 0xFF) << 24);
        }
        return ack[1] == COLORE_ACK_OK;
      }
      try {
        Thread.sleep(2);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        return false;
      }
    }
    return false;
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
          VMXPiRuntime.logError("VMXPiColore SendMessage", error[0]);
        }
      } finally {
        message.delete();
      }
    }
  }

  private int readNew(int address, byte[] data, int maxLen) {
    return readBlackboard(Integer.toUnsignedLong(address), data, maxLen, true);
  }

  /**
   * Read from blackboard. If alreadyRetrieved is true, only return data that has not been retrieved
   * before.
   */
  private int readBlackboard(long address, byte[] data, int maxLen, boolean alreadyRetrieved) {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen() || data == null || maxLen == 0) {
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
        long extId = address | 0x80000000L;
        if (!can.GetBlackboardEntry(stream, address, message, sysTimestamp, already, error)
            && !can.GetBlackboardEntry(stream, extId, message, sysTimestamp, already, error)) {
          return 0;
        }
        if (already[0]) {
          return 0;
        }
        int n = Short.toUnsignedInt(message.getDataSize());
        if (n > 8) {
          n = 8;
        }
        if (n > maxLen) {
          n = maxLen;
        }
        byte[] payload = message.getData();
        System.arraycopy(payload, 0, data, 0, n);
        return n;
      } finally {
        message.delete();
      }
    }
  }
}
