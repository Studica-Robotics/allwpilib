// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.dio;

import com.studica.vmx.DIOConfig;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiDigitalInput driver for VMXPi digital input channels. */
public class VMXPiDigitalInput implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;

  /** Creates a new {@link VMXPiDigitalInput} instance. */
  public VMXPiDigitalInput(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      VMXIO io = m_vmx.getIO();
      DIOConfig config = new DIOConfig();
      config.SetInputMode(DIOConfig.InputMode.PULLUP);
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_channel, VMXChannelCapability.DigitalInput),
          config,
          handle,
          error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("DigitalInput activation", error[0]);
      }
    }
  }

  /** Performs the get operation. */
  public boolean get() {
    boolean[] value = new boolean[1];
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DIO_Get(m_resource, value, error)) {
          VMXPiRuntime.logError("DigitalInput get", error[0]);
        }
      }
    }
    return value[0];
  }

  /** Returns the channel. */
  public int getChannel() {
    return m_channel;
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0 && m_vmx != null && m_vmx.IsOpen()) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DeallocateResource(m_resource, error)) {
          VMXPiRuntime.logError("DigitalInput deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
