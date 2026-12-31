// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.i2c;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.DirectBuffer;
import com.kauailabs.vmx.VMXPi;

/** VMXPiI2C driver for I2C devices on the VMXPi I2C bus. */
public class VMXPiI2C implements AutoCloseable {
  private final int m_deviceAddress;
  private final VMXPi m_vmx;
  private final int m_resource;

  public VMXPiI2C(int deviceAddress) {
    m_deviceAddress = deviceAddress;
    m_vmx = VMXPiRuntime.getVMXPi();
    m_resource = VMXPiRuntime.getI2CResource();
  }

  public int getDeviceAddress() {
    return m_deviceAddress;
  }

  public boolean transaction(
      byte[] dataToSend, int sendSize, byte[] dataReceived, int receiveSize) {
    if (m_resource < 0) {
      return false;
    }
    DirectBuffer tx =
        dataToSend != null && sendSize > 0 ? toBuffer(dataToSend, sendSize) : null;
    DirectBuffer rx = dataReceived != null && receiveSize > 0 ? new DirectBuffer(receiveSize) : null;
    try {
      int[] error = new int[1];
      boolean ok =
          m_vmx.getIO().I2C_Transaction(
              m_resource,
              (short) m_deviceAddress,
              tx != null ? tx.cast() : null,
              sendSize,
              rx != null ? rx.cast() : null,
              receiveSize,
              error);
      if (ok && rx != null) {
        fromBuffer(rx, dataReceived, receiveSize);
      }
      return ok;
    } finally {
      if (tx != null) {
        tx.delete();
      }
      if (rx != null) {
        rx.delete();
      }
    }
  }

  public boolean addressOnly() {
    return transaction(null, 0, null, 0);
  }

  public boolean write(int registerAddress, int data) {
    if (m_resource < 0) {
      return false;
    }
    DirectBuffer tx = new DirectBuffer(1);
    tx.setitem(0, (short) (data & 0xFF));
    try {
      return m_vmx.getIO().I2C_Write(
          m_resource,
          (short) m_deviceAddress,
          (short) registerAddress,
          tx.cast(),
          1,
          new int[1]);
    } finally {
      tx.delete();
    }
  }

  public boolean writeBulk(byte[] data, int count) {
    return transaction(data, count, null, 0);
  }

  public boolean read(int registerAddress, int count, byte[] buffer) {
    if (m_resource < 0 || buffer == null || count < 1) {
      return false;
    }
    DirectBuffer rx = new DirectBuffer(count);
    try {
      boolean ok =
          m_vmx.getIO().I2C_Read(
              m_resource,
              (short) m_deviceAddress,
              (short) registerAddress,
              rx.cast(),
              count,
              new int[1]);
      if (ok) {
        fromBuffer(rx, buffer, count);
      }
      return ok;
    } finally {
      rx.delete();
    }
  }

  public boolean readOnly(byte[] buffer, int count) {
    return transaction(null, 0, buffer, count);
  }

  public boolean verifySensor(int registerAddress, int count, byte[] expected) {
    if (expected == null || count < 1) {
      return false;
    }
    byte[] data = new byte[count];
    if (!read(registerAddress, count, data)) {
      return false;
    }
    for (int i = 0; i < count; i++) {
      if (data[i] != expected[i]) {
        return false;
      }
    }
    return true;
  }

  private static DirectBuffer toBuffer(byte[] data, int size) {
    DirectBuffer buffer = new DirectBuffer(size);
    for (int i = 0; i < size; i++) {
      buffer.setitem(i, (short) (data[i] & 0xFF));
    }
    return buffer;
  }

  private static void fromBuffer(DirectBuffer buffer, byte[] data, int size) {
    for (int i = 0; i < size; i++) {
      data[i] = (byte) (buffer.getitem(i) & 0xFF);
    }
  }

  @Override
  public void close() {}
}
