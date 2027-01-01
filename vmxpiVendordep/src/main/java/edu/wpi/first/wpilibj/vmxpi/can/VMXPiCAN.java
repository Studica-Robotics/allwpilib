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
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;

/** VMXPiCAN driver for the VMXPi CAN interface. */
public class VMXPiCAN implements AutoCloseable {
  private static final long kRemoteFrameFlag = 0x80000000L;

  private final int m_deviceId;
  private final int m_deviceManufacturer;
  private final int m_deviceType;
  private final VMXPi m_vmx;
  private final Map<Integer, CachedMessage> m_cache = new HashMap<>();
  private final Map<Integer, Long> m_lastNew = new HashMap<>();

  /** CAN frame data. */
  @SuppressWarnings("MemberName")
  public static class CANData {
    /** Contents of the CAN packet. */
    public final byte[] data = new byte[8];

    /** Length of packet in bytes. */
    public int length;

    /** CAN frame timestamp in milliseconds. */
    public long timestamp;
  }

  @SuppressWarnings("MemberName")
  private static final class CachedMessage {
    final byte[] data = new byte[8];
    int length;
    long timestamp;
    long sysTimestampUs;
    boolean valid;
  }

  /** Creates a new {@link VMXPiCAN} instance. */
  public VMXPiCAN(int deviceId) {
    this(deviceId, 0, 0);
  }

  /** Creates a new {@link VMXPiCAN} instance. */
  public VMXPiCAN(int deviceId, int deviceManufacturer, int deviceType) {
    m_deviceId = deviceId;
    m_deviceManufacturer = deviceManufacturer;
    m_deviceType = deviceType;
    m_vmx = VMXPiRuntime.getVMXPi();
  }

  private long createId(int apiId) {
    long id = 0;
    id |= (long) (m_deviceType & 0x1F) << 24;
    id |= (long) (m_deviceManufacturer & 0xFF) << 16;
    id |= (long) (apiId & 0x3FF) << 6;
    id |= m_deviceId & 0x3F;
    return id;
  }

  private void send(long messageId, byte[] data, int length, int periodMs) {
    if (m_vmx == null || !m_vmx.IsOpen()) {
      return;
    }
    int size = data == null ? 0 : Math.max(0, Math.min(length, 8));
    byte[] payload = new byte[8];
    if (data != null && size > 0) {
      System.arraycopy(data, 0, payload, 0, size);
    }
    synchronized (VMXPiRuntime.getLock()) {
      VMXCANMessage message = new VMXCANMessage();
      try {
        message.setMessageID(messageId);
        message.setData(payload);
        message.setDataSize((short) size);
        int[] error = new int[1];
        if (!m_vmx.getCAN().SendMessage(message, periodMs, error)) {
          VMXPiRuntime.logError("CAN send", error[0]);
        }
      } finally {
        message.delete();
      }
    }
  }

  /** Writes the packet. */
  public void writePacket(byte[] data, int apiId) {
    send(createId(apiId), data, data == null ? 0 : data.length, 0);
  }

  /** Writes the packet repeating. */
  public void writePacketRepeating(byte[] data, int apiId, int repeatMs) {
    send(createId(apiId), data, data == null ? 0 : data.length, repeatMs);
  }

  /** Writes the rtr frame. */
  public void writeRTRFrame(int length, int apiId) {
    send(createId(apiId) | kRemoteFrameFlag, null, length, 0);
  }

  /** Stops the packet repeating. */
  public void stopPacketRepeating(int apiId) {
    send(createId(apiId), null, 0, -1);
  }

  private CachedMessage poll(int apiId) {
    if (m_vmx == null || !m_vmx.IsOpen()) {
      return null;
    }
    long stream = VMXPiRuntime.getCANReceiveStream();
    if (stream == 0) {
      return null;
    }
    VMXCAN can = m_vmx.getCAN();
    VMXCANTimestampedMessage message = new VMXCANTimestampedMessage();
    try {
      BigInteger[] sysTimestamp = new BigInteger[1];
      boolean[] alreadyRetrieved = new boolean[1];
      int[] error = new int[1];
      if (!can.GetBlackboardEntry(
          stream, createId(apiId), message, sysTimestamp, alreadyRetrieved, error)) {
        return null;
      }
      CachedMessage cached = new CachedMessage();
      int length = Math.max(0, Math.min(Short.toUnsignedInt(message.getDataSize()), 8));
      byte[] payload = message.getData();
      System.arraycopy(payload, 0, cached.data, 0, Math.min(length, payload.length));
      cached.length = length;
      BigInteger sysTime = message.getSysTimeStampUS();
      if (sysTime == null && sysTimestamp[0] != null) {
        sysTime = sysTimestamp[0];
      }
      cached.sysTimestampUs = sysTime == null ? 0L : sysTime.longValue();
      cached.timestamp = cached.sysTimestampUs / 1000L;
      cached.valid = true;
      return cached;
    } finally {
      message.delete();
    }
  }

  private static void copyTo(CachedMessage cached, CANData data) {
    Arrays.fill(data.data, (byte) 0);
    System.arraycopy(cached.data, 0, data.data, 0, cached.length);
    data.length = cached.length;
    data.timestamp = cached.timestamp;
  }

  /** Reads the packet new. */
  public boolean readPacketNew(int apiId, CANData data) {
    synchronized (VMXPiRuntime.getLock()) {
      CachedMessage cached = poll(apiId);
      if (cached == null) {
        return false;
      }
      Long last = m_lastNew.get(apiId);
      if (last != null && last == cached.sysTimestampUs) {
        return false;
      }
      m_lastNew.put(apiId, cached.sysTimestampUs);
      copyTo(cached, data);
      return true;
    }
  }

  /** Reads the packet latest. */
  public boolean readPacketLatest(int apiId, CANData data) {
    synchronized (VMXPiRuntime.getLock()) {
      CachedMessage cached = poll(apiId);
      if (cached != null) {
        m_cache.put(apiId, cached);
      }
      CachedMessage latest = m_cache.get(apiId);
      if (latest == null || !latest.valid) {
        return false;
      }
      copyTo(latest, data);
      return true;
    }
  }

  /** Reads the packet timeout. */
  public boolean readPacketTimeout(int apiId, int timeoutMs, CANData data) {
    synchronized (VMXPiRuntime.getLock()) {
      CachedMessage cached = poll(apiId);
      if (cached != null) {
        m_cache.put(apiId, cached);
      }
      CachedMessage latest = m_cache.get(apiId);
      if (latest == null || !latest.valid) {
        return false;
      }
      long nowMs = getTimestampBaseTime();
      if (nowMs < latest.timestamp || nowMs - latest.timestamp > timeoutMs) {
        return false;
      }
      copyTo(latest, data);
      return true;
    }
  }

  /** Returns the timestamp base time. */
  public static long getTimestampBaseTime() {
    return VMXPiRuntime.getTimestampBaseTime();
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    // The CAN receive stream is shared process-wide by VMXPiRuntime.
  }
}
