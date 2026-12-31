// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiCAN driver skeleton for VMXPi. */
public class VMXPiCAN implements AutoCloseable {
  private final int m_deviceId;
  private final int m_deviceManufacturer;
  private final int m_deviceType;

  /** Creates a new VMXPiCAN. */
  public VMXPiCAN(int deviceId) {
    this(deviceId, 0, 0);
  }

  public VMXPiCAN(int deviceId, int deviceManufacturer, int deviceType) {
    m_deviceId = deviceId;
    m_deviceManufacturer = deviceManufacturer;
    m_deviceType = deviceType;
  }

  public void writePacket(byte[] data, int apiId) {
    throw new UnsupportedOperationException("VMXPiCAN.writePacket not implemented");
  }

  public void writePacketRepeating(byte[] data, int apiId, int repeatMs) {
    throw new UnsupportedOperationException("VMXPiCAN.writePacketRepeating not implemented");
  }

  public void writeRTRFrame(int length, int apiId) {
    throw new UnsupportedOperationException("VMXPiCAN.writeRTRFrame not implemented");
  }

  public void stopPacketRepeating(int apiId) {
    throw new UnsupportedOperationException("VMXPiCAN.stopPacketRepeating not implemented");
  }

  public boolean readPacketNew(int apiId, CANData data) {
    throw new UnsupportedOperationException("VMXPiCAN.readPacketNew not implemented");
  }

  public boolean readPacketLatest(int apiId, CANData data) {
    throw new UnsupportedOperationException("VMXPiCAN.readPacketLatest not implemented");
  }

  public boolean readPacketTimeout(int apiId, int timeoutMs, CANData data) {
    throw new UnsupportedOperationException("VMXPiCAN.readPacketTimeout not implemented");
  }

  public static long getTimestampBaseTime() {
    throw new UnsupportedOperationException("VMXPiCAN.getTimestampBaseTime not implemented");
  }

  /** CAN frame data. */
  public static class CANData {
    /** Contents of the CAN packet. */
    public final byte[] data = new byte[8];
    /** Length of packet in bytes. */
    public int length;
    /** CAN frame timestamp in milliseconds. */
    public long timestamp;
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
