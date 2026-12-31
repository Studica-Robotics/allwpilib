// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

/** VMXPiI2C driver skeleton for VMXPi. */
public class VMXPiI2C implements AutoCloseable {
  private final int m_deviceAddress;

  /** Creates a new VMXPiI2C. */
  public VMXPiI2C(int deviceAddress) {
    m_deviceAddress = deviceAddress;
  }

  public int getDeviceAddress() {
    throw new UnsupportedOperationException("VMXPiI2C.getDeviceAddress not implemented");
  }

  public boolean transaction(byte[] dataToSend, int sendSize, byte[] dataReceived, int receiveSize) {
    throw new UnsupportedOperationException("VMXPiI2C.transaction not implemented");
  }

  public boolean addressOnly() {
    throw new UnsupportedOperationException("VMXPiI2C.addressOnly not implemented");
  }

  public boolean write(int registerAddress, int data) {
    throw new UnsupportedOperationException("VMXPiI2C.write not implemented");
  }

  public boolean writeBulk(byte[] data, int count) {
    throw new UnsupportedOperationException("VMXPiI2C.writeBulk not implemented");
  }

  public boolean read(int registerAddress, int count, byte[] buffer) {
    throw new UnsupportedOperationException("VMXPiI2C.read not implemented");
  }

  public boolean readOnly(byte[] buffer, int count) {
    throw new UnsupportedOperationException("VMXPiI2C.readOnly not implemented");
  }

  public boolean verifySensor(int registerAddress, int count, byte[] expected) {
    throw new UnsupportedOperationException("VMXPiI2C.verifySensor not implemented");
  }

  @Override
  public void close() {
    // TODO: release hardware resources
  }
}
