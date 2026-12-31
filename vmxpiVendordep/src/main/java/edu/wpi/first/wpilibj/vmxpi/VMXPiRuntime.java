// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi;

import com.studica.vmx.I2CConfig;
import com.studica.vmx.VMXCAN;
import com.studica.vmx.VMXChannelCapability;
import com.studica.vmx.VMXChannelInfo;
import com.studica.vmx.VMXIO;
import com.studica.vmx.VMXPi;
import java.math.BigInteger;

/** Process-wide VMXPi SDK access. */
public final class VMXPiRuntime {
  private static final Object s_lock = new Object();
  private static VMXPi s_vmx;
  private static int s_i2cResource = -1;
  private static boolean s_i2cInitialized;
  private static long s_canStream;
  private static boolean s_canInitialized;

  private VMXPiRuntime() {}

  /** Returns the lock that guards all access to the process-wide VMXPi SDK. */
  public static Object getLock() {
    return s_lock;
  }

  /** Logs a VMXPi SDK error. */
  public static void logError(String context, int error) {
    System.err.printf("VMXPi %s: error %d%n", context, error);
  }

  /** Returns the vmx pi. */
  public static VMXPi getVMXPi() {
    synchronized (s_lock) {
      if (s_vmx == null) {
        s_vmx = new VMXPi(true, (short) 50);
      }
      return s_vmx;
    }
  }

  /** Returns the 2 c resource. */
  public static int getI2CResource() {
    synchronized (s_lock) {
      if (s_i2cInitialized) {
        return s_i2cResource;
      }
      VMXPi vmx = getVMXPi();
      if (vmx.IsOpen()) {
        VMXIO io = vmx.getIO();
        short sda = io.GetSoleChannelIndex(VMXChannelCapability.I2C_SDA);
        short scl = io.GetSoleChannelIndex(VMXChannelCapability.I2C_SCL);
        VMXChannelInfo sdaInfo = new VMXChannelInfo(sda, VMXChannelCapability.I2C_SDA);
        VMXChannelInfo sclInfo = new VMXChannelInfo(scl, VMXChannelCapability.I2C_SCL);
        I2CConfig config = new I2CConfig();
        int[] handle = new int[1];
        int[] error = new int[1];
        if (io.ActivateDualchannelResource(sdaInfo, sclInfo, config, handle, error)) {
          s_i2cResource = handle[0] & 0xFFFF;
        } else {
          logError("I2C resource activation", error[0]);
        }
      }
      s_i2cInitialized = true;
      return s_i2cResource;
    }
  }

  /** Returns the can receive stream. */
  public static long getCANReceiveStream() {
    synchronized (s_lock) {
      if (s_canInitialized) {
        return s_canStream;
      }
      VMXPi vmx = getVMXPi();
      if (vmx.IsOpen()) {
        VMXCAN can = vmx.getCAN();
        long[] handle = new long[1];
        int[] error = new int[1];
        if (can.OpenReceiveStream(handle, 0L, 0L, 100L, error)) {
          if (!can.EnableReceiveStreamBlackboard(handle[0], true, error)) {
            logError("CAN receive stream blackboard enable", error[0]);
          }
          if (!can.SetMode(VMXCAN.VMXCANMode.VMXCAN_NORMAL, error)) {
            logError("CAN mode normal", error[0]);
          }
          s_canStream = handle[0];
        } else {
          logError("CAN receive stream open", error[0]);
        }
      }
      s_canInitialized = true;
      return s_canStream;
    }
  }

  /** Returns the timestamp base time. */
  public static long getTimestampBaseTime() {
    synchronized (s_lock) {
      VMXPi vmx = getVMXPi();
      if (vmx == null || !vmx.IsOpen()) {
        return 0L;
      }
      BigInteger microseconds = vmx.getTime().GetCurrentTotalMicroseconds();
      return microseconds.divide(BigInteger.valueOf(1000L)).longValue();
    }
  }
}
