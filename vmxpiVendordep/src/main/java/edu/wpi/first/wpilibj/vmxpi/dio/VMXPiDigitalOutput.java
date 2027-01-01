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

/** VMXPiDigitalOutput driver for VMXPi digital output channels. */
public class VMXPiDigitalOutput implements AutoCloseable {
  private final int m_channel;
  private final VMXPi m_vmx;
  private int m_resource = -1;

  /** Creates a new {@link VMXPiDigitalOutput} instance. */
  public VMXPiDigitalOutput(int channel) {
    m_channel = channel;
    m_vmx = VMXPiRuntime.getVMXPi();
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      VMXIO io = m_vmx.getIO();
      DIOConfig config = new DIOConfig(DIOConfig.OutputMode.PUSHPULL);
      int[] handle = new int[1];
      int[] error = new int[1];
      if (io.ActivateSinglechannelResource(
          new VMXChannelInfo((short) m_channel, VMXChannelCapability.DigitalOutput),
          config,
          handle,
          error)) {
        m_resource = handle[0] & 0xFFFF;
      } else {
        VMXPiRuntime.logError("DigitalOutput activation", error[0]);
      }
    }
  }

  /** Performs the set operation. */
  public void set(boolean value) {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DIO_Set(m_resource, value, error)) {
          VMXPiRuntime.logError("DigitalOutput set", error[0]);
        }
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
          VMXPiRuntime.logError("DigitalOutput get", error[0]);
        }
      }
    }
    return value[0];
  }

  /** Performs the toggle operation. */
  public void toggle() {
    set(!get());
  }

  /** Performs the pulse microseconds operation. */
  public void pulseMicroseconds(int microseconds) {
    long pulse = Math.max(0L, (long) microseconds);
    synchronized (VMXPiRuntime.getLock()) {
      if (m_resource >= 0) {
        int[] error = new int[1];
        if (!m_vmx.getIO().DIO_Pulse(m_resource, true, pulse, error)) {
          VMXPiRuntime.logError("DigitalOutput pulse", error[0]);
        }
      }
    }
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
          VMXPiRuntime.logError("DigitalOutput deallocate", error[0]);
        }
        m_resource = -1;
      }
    }
  }
}
