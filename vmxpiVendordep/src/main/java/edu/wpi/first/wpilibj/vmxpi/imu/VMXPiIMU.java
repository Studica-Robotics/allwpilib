// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.imu;

import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

import com.kauailabs.vmx.AHRS;
import com.kauailabs.vmx.VMXPi;

/** VMXPiIMU driver for the VMXPi onboard navX-compatible IMU. */
public class VMXPiIMU {
  private final VMXPi m_vmx;

  public VMXPiIMU() {
    m_vmx = VMXPiRuntime.getVMXPi();
  }

  public double getYaw() {
    return m_vmx.getAHRS().GetYaw();
  }

  public double getPitch() {
    return m_vmx.getAHRS().GetPitch();
  }

  public double getRoll() {
    return m_vmx.getAHRS().GetRoll();
  }

  public double getCompassHeading() {
    return m_vmx.getAHRS().GetCompassHeading();
  }

  public double getFusedHeading() {
    return m_vmx.getAHRS().GetFusedHeading();
  }

  public double getAngle() {
    return m_vmx.getAHRS().GetAngle();
  }

  public double getRate() {
    return m_vmx.getAHRS().GetRate();
  }

  public double getQuaternionW() {
    return m_vmx.getAHRS().GetQuaternionW();
  }

  public double getQuaternionX() {
    return m_vmx.getAHRS().GetQuaternionX();
  }

  public double getQuaternionY() {
    return m_vmx.getAHRS().GetQuaternionY();
  }

  public double getQuaternionZ() {
    return m_vmx.getAHRS().GetQuaternionZ();
  }

  public double getWorldLinearAccelX() {
    return m_vmx.getAHRS().GetWorldLinearAccelX();
  }

  public double getWorldLinearAccelY() {
    return m_vmx.getAHRS().GetWorldLinearAccelY();
  }

  public double getWorldLinearAccelZ() {
    return m_vmx.getAHRS().GetWorldLinearAccelZ();
  }

  public double getVelocityX() {
    return m_vmx.getAHRS().GetVelocityX();
  }

  public double getVelocityY() {
    return m_vmx.getAHRS().GetVelocityY();
  }

  public double getVelocityZ() {
    return m_vmx.getAHRS().GetVelocityZ();
  }

  public double getDisplacementX() {
    return m_vmx.getAHRS().GetDisplacementX();
  }

  public double getDisplacementY() {
    return m_vmx.getAHRS().GetDisplacementY();
  }

  public double getDisplacementZ() {
    return m_vmx.getAHRS().GetDisplacementZ();
  }

  public double getRawGyroX() {
    return m_vmx.getAHRS().GetRawGyroX();
  }

  public double getRawGyroY() {
    return m_vmx.getAHRS().GetRawGyroY();
  }

  public double getRawGyroZ() {
    return m_vmx.getAHRS().GetRawGyroZ();
  }

  public double getRawAccelX() {
    return m_vmx.getAHRS().GetRawAccelX();
  }

  public double getRawAccelY() {
    return m_vmx.getAHRS().GetRawAccelY();
  }

  public double getRawAccelZ() {
    return m_vmx.getAHRS().GetRawAccelZ();
  }

  public double getRawMagX() {
    return m_vmx.getAHRS().GetRawMagX();
  }

  public double getRawMagY() {
    return m_vmx.getAHRS().GetRawMagY();
  }

  public double getRawMagZ() {
    return m_vmx.getAHRS().GetRawMagZ();
  }

  public double getBarometricPressure() {
    return m_vmx.getAHRS().GetBarometricPressure();
  }

  public double getAltitude() {
    return m_vmx.getAHRS().GetAltitude();
  }

  public double getPressure() {
    return m_vmx.getAHRS().GetPressure();
  }

  public double getTempC() {
    return m_vmx.getAHRS().GetTempC();
  }

  public boolean isConnected() {
    return m_vmx.getAHRS().IsConnected();
  }

  public boolean isCalibrating() {
    return m_vmx.getAHRS().IsCalibrating();
  }

  public boolean isMoving() {
    return m_vmx.getAHRS().IsMoving();
  }

  public boolean isRotating() {
    return m_vmx.getAHRS().IsRotating();
  }

  public boolean isMagneticDisturbance() {
    return m_vmx.getAHRS().IsMagneticDisturbance();
  }

  public boolean isMagnetometerCalibrated() {
    return m_vmx.getAHRS().IsMagnetometerCalibrated();
  }

  public boolean isAltitudeValid() {
    return m_vmx.getAHRS().IsAltitudeValid();
  }

  public int getActualUpdateRate() {
    return (int) m_vmx.getAHRS().GetActualUpdateRate();
  }

  public int getRequestedUpdateRate() {
    return (int) m_vmx.getAHRS().GetRequestedUpdateRate();
  }

  public int getByteCount() {
    return (int) m_vmx.getAHRS().GetByteCount();
  }

  public int getUpdateCount() {
    return (int) m_vmx.getAHRS().GetUpdateCount();
  }

  public void zeroYaw() {
    m_vmx.getAHRS().ZeroYaw();
  }

  public void reset() {
    m_vmx.getAHRS().Reset();
  }

  public void resetDisplacement() {
    m_vmx.getAHRS().ResetDisplacement();
  }

  public void stop() {
    m_vmx.getAHRS().Stop();
  }
}
