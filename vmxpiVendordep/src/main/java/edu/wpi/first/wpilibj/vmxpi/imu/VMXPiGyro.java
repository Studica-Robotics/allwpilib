// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.imu;

import com.studica.vmx.VMXPi;
import edu.wpi.first.hal.SimDevice;
import edu.wpi.first.hal.SimDevice.Direction;
import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/**
 * Use a rate gyro to return the robot's heading relative to a starting position.
 *
 * <p>This class uses the VMXPi onboard navX-compatible IMU through the VMXPi SDK. In simulation it
 * falls back to the "Gyro:VMXPiGyro" SimDevice when present.
 */
public class VMXPiGyro implements AutoCloseable {
  private final VMXPi m_vmx;
  private final SimDevice m_simDevice;
  private final SimDouble m_simRateX;
  private final SimDouble m_simRateY;
  private final SimDouble m_simRateZ;
  private final SimDouble m_simAngleX;
  private final SimDouble m_simAngleY;
  private final SimDouble m_simAngleZ;

  private volatile double m_angleXOffset;
  private volatile double m_angleYOffset;
  private volatile double m_angleZOffset;

  /** Create a new VMXPiGyro. */
  @SuppressWarnings("this-escape")
  public VMXPiGyro() {
    m_vmx = VMXPiRuntime.getVMXPi();
    SimDevice simDevice = null;
    SimDouble rateX = null;
    SimDouble rateY = null;
    SimDouble rateZ = null;
    SimDouble angleX = null;
    SimDouble angleY = null;
    SimDouble angleZ = null;
    if (RobotBase.isSimulation()) {
      simDevice = SimDevice.create("Gyro:VMXPiGyro");
      if (simDevice != null) {
        simDevice.createBoolean("init", Direction.kOutput, true);
        rateX = simDevice.createDouble("rate_x", Direction.kInput, 0.0);
        rateY = simDevice.createDouble("rate_y", Direction.kInput, 0.0);
        rateZ = simDevice.createDouble("rate_z", Direction.kInput, 0.0);
        angleX = simDevice.createDouble("angle_x", Direction.kInput, 0.0);
        angleY = simDevice.createDouble("angle_y", Direction.kInput, 0.0);
        angleZ = simDevice.createDouble("angle_z", Direction.kInput, 0.0);
      }
    }
    m_simDevice = simDevice;
    m_simRateX = rateX;
    m_simRateY = rateY;
    m_simRateZ = rateZ;
    m_simAngleX = angleX;
    m_simAngleY = angleY;
    m_simAngleZ = angleZ;
  }

  /**
   * Get the rate of turn in degrees-per-second around the X-axis.
   *
   * @return rate of turn in degrees-per-second
   */
  public double getRateX() {
    if (m_simRateX != null) {
      return m_simRateX.get();
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawGyroX();
    }
  }

  /**
   * Get the rate of turn in degrees-per-second around the Y-axis.
   *
   * @return rate of turn in degrees-per-second
   */
  public double getRateY() {
    if (m_simRateY != null) {
      return m_simRateY.get();
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawGyroY();
    }
  }

  /**
   * Get the rate of turn in degrees-per-second around the Z-axis.
   *
   * @return rate of turn in degrees-per-second
   */
  public double getRateZ() {
    if (m_simRateZ != null) {
      return m_simRateZ.get();
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRate();
    }
  }

  /**
   * Get the currently reported angle around the X-axis.
   *
   * @return current angle around X-axis in degrees
   */
  public double getAngleX() {
    if (m_simAngleX != null) {
      return m_simAngleX.get() - m_angleXOffset;
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRoll();
    }
  }

  /**
   * Get the currently reported angle around the Y-axis.
   *
   * @return current angle around Y-axis in degrees
   */
  public double getAngleY() {
    if (m_simAngleY != null) {
      return m_simAngleY.get() - m_angleYOffset;
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetPitch();
    }
  }

  /**
   * Get the currently reported angle around the Z-axis.
   *
   * @return current angle around Z-axis in degrees
   */
  public double getAngleZ() {
    if (m_simAngleZ != null) {
      return m_simAngleZ.get() - m_angleZOffset;
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetYaw();
    }
  }

  /** Reset the gyro angles to 0. */
  public void reset() {
    if (m_simAngleX != null) {
      m_angleXOffset = m_simAngleX.get();
      m_angleYOffset = m_simAngleY.get();
      m_angleZOffset = m_simAngleZ.get();
      return;
    }
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      m_vmx.getAHRS().ZeroYaw();
    }
  }

  /**
   * Return the actual angle in degrees that the robot is currently facing.
   *
   * @return the current heading of the robot in degrees.
   */
  public double getAngle() {
    return getAngleZ();
  }

  /**
   * Return the rate of rotation of the gyro.
   *
   * @return the current rate in degrees per second
   */
  public double getRate() {
    return getRateZ();
  }

  /** Close out the SimDevice. */
  @Override
  public void close() {
    if (m_simDevice != null) {
      m_simDevice.close();
    }
  }
}
