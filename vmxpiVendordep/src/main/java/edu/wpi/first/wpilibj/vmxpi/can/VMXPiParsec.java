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

/** VMXPiParsec driver for VMXPiParsec ToF sensor over CAN. */
public class VMXPiParsec implements AutoCloseable {
  private static final long PARSEC_BASE = 0x060C0000L;
  private static final int PARSEC_OFFSET = 0x40;

  // API indices (GetAddress(index))
  public static final int PARSEC_META = 0;
  private static final int PARSEC_DATA0 = 1;
  public static final int PARSEC_DATA1 = 2;
  public static final int PARSEC_DATA2 = 3;
  public static final int PARSEC_DATA3 = 4;
  private static final int PARSEC_ACK = 5; // answers every SET_* command
  private static final int PARSEC_GETCONFIG = 16;
  private static final int PARSEC_CMD_RESP = 17; // GETCONFIG reply
  private static final int PARSEC_SET_OUTPUT_RATE = 18; // [hz]
  private static final int PARSEC_SET_RESOLUTION = 19; // [16 | 64]
  private static final int PARSEC_SET_FREQUENCY = 20; // [hz]
  private static final int PARSEC_SET_ZONE_MASK = 21; // [mask u64 LE]

  // ACK payload: [0]=command API index, [1]=status, [2..5]=value u32 LE
  public static final int PARSEC_ACK_OK = 0;
  public static final int PARSEC_ACK_BAD_LENGTH = 1;
  public static final int PARSEC_ACK_BAD_ARGUMENT = 2;
  public static final int PARSEC_ACK_EEPROM = 3;
  public static final int PARSEC_ACK_DEVICE = 4;

  /** SendCommand result when no ACK arrived. */
  public static final int PARSEC_ACK_TIMEOUT = -1;

  // DATA frames: bit 7 of block byte set when frame has 64 zones (else 16).
  public static final int PARSEC_BLOCK_64_ZONES = 0x80;

  private static final int K_ZONES_PER_BLOCK = 3;
  private static final long K_MAX_PARTIAL_AGE_MS = 100;
  private static final int K_REPLY_TIMEOUT_MS = 200;
  private static final int K_RESOLUTION_TIMEOUT_MS = 1000;

  /** Sensor configuration from GETCONFIG reply. */
  @SuppressWarnings("MemberName")
  public static class Config {
    public int version;
    public boolean distanceEnabled;
    public boolean canFd;
    public boolean canBrs;
    public int canId;
    public final int[] firmware = {0, 0, 0};
  }

  private final int m_canID;
  private final VMXPi m_vmx;
  private boolean m_open;

  // Frame being assembled from DATA0 blocks.
  private volatile boolean m_partialActive;
  private volatile int m_partialSeq;
  private volatile int m_partialZones;
  private volatile int m_partialBlocks; // received blocks, one bit each
  private volatile long m_partialStart;
  private final int[] m_partialFdist = new int[64];

  /**
   * Creates a new VMXPiParsec.
   *
   * @param canID Device CAN ID (0..63), must match device's CANID setting.
   */
  public VMXPiParsec(int canID) {
    m_canID = canID;
    m_vmx = VMXPiRuntime.getVMXPi();
    if (m_vmx != null && m_vmx.IsOpen() && canID >= 0 && canID <= 63) {
      m_open = true;
    }
  }

  /** CAN address for this device: PARSEC_BASE + PARSEC_OFFSET * index + canID. */
  public long getAddress(int index) {
    return getAddressForCanID(m_canID, index);
  }

  /** CAN address for any canID (for scanning). */
  public static long getAddressForCanID(int canID, int index) {
    return PARSEC_BASE + canID + (long) PARSEC_OFFSET * index;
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
   * Sends GETCONFIG and waits for the reply.
   *
   * @param out output config object
   * @return false if none arrived
   */
  public boolean getConfig(Config out) {
    if (out == null || !m_open) {
      return false;
    }
    long replyId = getAddress(PARSEC_CMD_RESP);
    byte[] data = new byte[8];
    // Drop a stale reply so it isn't taken for the answer.
    readBlackboard((int) replyId, data, data.length, true);

    byte[] req = new byte[8];
    if (!writeRaw((int) getAddress(PARSEC_GETCONFIG), req, req.length)) {
      return false;
    }

    long deadline = VMXPiRuntime.getTimestampBaseTime() + K_REPLY_TIMEOUT_MS;
    while (VMXPiRuntime.getTimestampBaseTime() < deadline) {
      if (readBlackboard((int) replyId, data, data.length, true) >= 8) {
        out.version = data[0] & 0xFF;
        out.distanceEnabled = data[1] != 0;
        out.canFd = data[2] != 0;
        out.canBrs = data[3] != 0;
        out.canId = data[4] & 0x3F;
        out.firmware[0] = data[5] & 0xFF;
        out.firmware[1] = data[6] & 0xFF;
        out.firmware[2] = data[7] & 0xFF;
        return true;
      }
      try {
        Thread.sleep(1);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        return false;
      }
    }
    return false;
  }

  /*
   * Settings. Each waits for the device's ACK and returns its status
   * (PARSEC_ACK_OK on success) or PARSEC_ACK_TIMEOUT. They only change RAM,
   * so a power cycle restores the sensor's saved values.
   */

  /** Frames per second sent, 1-60 (4x4 reaches 60, 8x8 15). */
  public int setOutputRate(int hz) {
    return sendCommand(PARSEC_SET_OUTPUT_RATE, new byte[] {(byte) hz}, K_REPLY_TIMEOUT_MS);
  }

  /** 16 (4x4) or 64 (8x8). Restarts ranging at 15 Hz, so set rates afterwards. */
  public int setResolution(int zones) {
    return sendCommand(PARSEC_SET_RESOLUTION, new byte[] {(byte) zones}, K_RESOLUTION_TIMEOUT_MS);
  }

  /** Ranging frequency, 1-60 Hz. */
  public int setRangingFrequency(int hz) {
    return sendCommand(PARSEC_SET_FREQUENCY, new byte[] {(byte) hz}, K_REPLY_TIMEOUT_MS);
  }

  /** Enabled zones, one bit each; masked zones read -1. */
  public int setZoneMask(long mask) {
    byte[] payload = new byte[8];
    for (int i = 0; i < 8; i++) {
      payload[i] = (byte) (mask >> (8 * i));
    }
    return sendCommand(PARSEC_SET_ZONE_MASK, payload, K_REPLY_TIMEOUT_MS);
  }

  /**
   * Reassembles distance frames from the DATA0 burst. Drains whatever has arrived without waiting;
   * a frame split across calls is kept until its last block arrives (or dropped if it is over 100
   * ms old).
   *
   * @param seqOut optional output; set to frame sequence number
   * @param zonesOut optional output; set to 16 or 64
   * @param fdist output array, at least maxZones elements; filled with int16 mm; -1 = masked or
   *     missing, -2 = no reading
   * @param maxZones typically 64
   * @return zones filled if a new frame completed since the last call, 0 if none did, or -1 on
   *     error
   */
  public int readDataStreamCAN2(int[] seqOut, int[] zonesOut, int[] fdist, int maxZones) {
    if (!m_open || fdist == null || maxZones <= 0 || maxZones > 64) {
      return -1;
    }

    int filled = 0;
    long now = VMXPiRuntime.getTimestampBaseTime();

    // Read the latest DATA0 frame from the blackboard and try to assemble it.
    byte[] data = new byte[8];
    int n = readBlackboard((int) getAddress(PARSEC_DATA0), data, data.length, false);
    if (n >= 8 && feedBlock(data, now)) {
      filled = Math.min(m_partialZones, maxZones);
      System.arraycopy(m_partialFdist, 0, fdist, 0, filled);
      if (seqOut != null) {
        seqOut[0] = m_partialSeq;
      }
      if (zonesOut != null) {
        zonesOut[0] = m_partialZones;
      }
    }
    return filled;
  }

  /** Raw Write: send one CAN frame of up to 8 bytes to the given address. */
  public boolean write(int address, byte[] data, int periodMs) {
    if (!m_open || data == null || data.length == 0) {
      return false;
    }
    int len = Math.min(data.length, 8);
    send(Integer.toUnsignedLong(address), data, len, periodMs);
    return true;
  }

  /** Read latest frame for address from blackboard. Returns bytes copied, 0 on failure. */
  public int read(int address, byte[] data, int maxLen) {
    return readBlackboard(address, data, maxLen, false);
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

  private boolean writeRaw(int address, byte[] data, int len) {
    if (!m_open || data == null || len == 0 || len > 8) {
      return false;
    }
    send(Integer.toUnsignedLong(address), data, len, 0);
    return true;
  }

  private int sendCommand(int index, byte[] payload, long timeoutMs) {
    long ackId = getAddress(PARSEC_ACK);
    byte[] ack = new byte[8];
    readBlackboard((int) ackId, ack, ack.length, true); // drop a stale ACK

    if (!write((int) getAddress(index), payload, payload.length)) {
      return PARSEC_ACK_TIMEOUT;
    }

    long deadline = VMXPiRuntime.getTimestampBaseTime() + timeoutMs;
    while (VMXPiRuntime.getTimestampBaseTime() < deadline) {
      if (readBlackboard((int) ackId, ack, ack.length, true) >= 6 && ack[0] == index) {
        return ack[1] & 0xFF;
      }
      try {
        Thread.sleep(1);
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
        return PARSEC_ACK_TIMEOUT;
      }
    }
    return PARSEC_ACK_TIMEOUT;
  }

  private static short rd16(byte[] p, int at) {
    return (short) ((p[at] & 0xFF) | ((p[at + 1] & 0xFF) << 8));
  }

  private static int blocksFor(int zones) {
    return (zones + K_ZONES_PER_BLOCK - 1) / K_ZONES_PER_BLOCK;
  }

  private static int countBits(int v) {
    int n = 0;
    for (; v != 0; v &= v - 1) {
      n++;
    }
    return n;
  }

  /** Adds one DATA0 block to the frame being assembled. Returns true when it completes. */
  @SuppressWarnings("PMD.UnusedAssignment")
  private boolean feedBlock(byte[] d, long now) {
    int seq = d[0] & 0xFF;
    int block = d[1] & ~PARSEC_BLOCK_64_ZONES;
    int zones = (d[1] & PARSEC_BLOCK_64_ZONES) != 0 ? 64 : 16;

    if (m_partialActive && now - m_partialStart > K_MAX_PARTIAL_AGE_MS
        || !m_partialActive
        || m_partialSeq != seq
        || m_partialZones != zones) {
      m_partialActive = true;
      m_partialSeq = seq;
      m_partialZones = zones;
      m_partialBlocks = 0;
      m_partialStart = now;
      for (int i = 0; i < 64; i++) {
        m_partialFdist[i] = -1;
      }
    }

    int expected = blocksFor(zones);
    if (block >= expected) {
      return false;
    }
    for (int i = 0; i < K_ZONES_PER_BLOCK; i++) {
      int zone = block * K_ZONES_PER_BLOCK + i;
      if (zone < zones) {
        m_partialFdist[zone] = rd16(d, 2 + 2 * i);
      }
    }
    m_partialBlocks |= 1 << block;
    if (countBits(m_partialBlocks) == expected) {
      m_partialActive = false;
      return true;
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
          VMXPiRuntime.logError("VMXPiParsec SendMessage", error[0]);
        }
      } finally {
        message.delete();
      }
    }
  }
}
