// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.imu;

import com.studica.vmx.VMXPi;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiIMU driver for the VMXPi onboard navX-compatible IMU. */
public class VMXPiIMU {
  private final VMXPi m_vmx;

  /** Creates a new {@link VMXPiIMU} instance. */
  public VMXPiIMU() {
    m_vmx = VMXPiRuntime.getVMXPi();
  }

  /** Returns the yaw. */
  public double getYaw() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetYaw();
    }
  }

  /** Returns the pitch. */
  public double getPitch() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetPitch();
    }
  }

  /** Returns the roll. */
  public double getRoll() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRoll();
    }
  }

  /** Returns the compass heading. */
  public double getCompassHeading() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetCompassHeading();
    }
  }

  /** Returns the fused heading. */
  public double getFusedHeading() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetFusedHeading();
    }
  }

  /** Returns the angle. */
  public double getAngle() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetAngle();
    }
  }

  /** Returns the rate. */
  public double getRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRate();
    }
  }

  /** Returns the quaternion w. */
  public double getQuaternionW() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetQuaternionW();
    }
  }

  /** Returns the quaternion x. */
  public double getQuaternionX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetQuaternionX();
    }
  }

  /** Returns the quaternion y. */
  public double getQuaternionY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetQuaternionY();
    }
  }

  /** Returns the quaternion z. */
  public double getQuaternionZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetQuaternionZ();
    }
  }

  /** Returns the world linear accel x. */
  public double getWorldLinearAccelX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetWorldLinearAccelX();
    }
  }

  /** Returns the world linear accel y. */
  public double getWorldLinearAccelY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetWorldLinearAccelY();
    }
  }

  /** Returns the world linear accel z. */
  public double getWorldLinearAccelZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetWorldLinearAccelZ();
    }
  }

  /** Returns the velocity x. */
  public double getVelocityX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetVelocityX();
    }
  }

  /** Returns the velocity y. */
  public double getVelocityY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetVelocityY();
    }
  }

  /** Returns the velocity z. */
  public double getVelocityZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetVelocityZ();
    }
  }

  /** Returns the displacement x. */
  public double getDisplacementX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetDisplacementX();
    }
  }

  /** Returns the displacement y. */
  public double getDisplacementY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetDisplacementY();
    }
  }

  /** Returns the displacement z. */
  public double getDisplacementZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetDisplacementZ();
    }
  }

  /** Returns the raw gyro x. */
  public double getRawGyroX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawGyroX();
    }
  }

  /** Returns the raw gyro y. */
  public double getRawGyroY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawGyroY();
    }
  }

  /** Returns the raw gyro z. */
  public double getRawGyroZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawGyroZ();
    }
  }

  /** Returns the raw accel x. */
  public double getRawAccelX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawAccelX();
    }
  }

  /** Returns the raw accel y. */
  public double getRawAccelY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawAccelY();
    }
  }

  /** Returns the raw accel z. */
  public double getRawAccelZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawAccelZ();
    }
  }

  /** Returns the raw mag x. */
  public double getRawMagX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawMagX();
    }
  }

  /** Returns the raw mag y. */
  public double getRawMagY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawMagY();
    }
  }

  /** Returns the raw mag z. */
  public double getRawMagZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetRawMagZ();
    }
  }

  /** Returns the barometric pressure. */
  public double getBarometricPressure() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetBarometricPressure();
    }
  }

  /** Returns the altitude. */
  public double getAltitude() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetAltitude();
    }
  }

  /** Returns the pressure. */
  public double getPressure() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetPressure();
    }
  }

  /** Returns the temp c. */
  public double getTempC() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return m_vmx.getAHRS().GetTempC();
    }
  }

  /** Returns whether connected. */
  public boolean isConnected() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsConnected();
    }
  }

  /** Returns whether calibrating. */
  public boolean isCalibrating() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsCalibrating();
    }
  }

  /** Returns whether moving. */
  public boolean isMoving() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsMoving();
    }
  }

  /** Returns whether rotating. */
  public boolean isRotating() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsRotating();
    }
  }

  /** Returns whether magnetic disturbance. */
  public boolean isMagneticDisturbance() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsMagneticDisturbance();
    }
  }

  /** Returns whether magnetometer calibrated. */
  public boolean isMagnetometerCalibrated() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsMagnetometerCalibrated();
    }
  }

  /** Returns whether altitude valid. */
  public boolean isAltitudeValid() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return m_vmx.getAHRS().IsAltitudeValid();
    }
  }

  /** Returns the actual update rate. */
  public int getActualUpdateRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0;
      }
      return m_vmx.getAHRS().GetActualUpdateRate();
    }
  }

  /** Returns the requested update rate. */
  public int getRequestedUpdateRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0;
      }
      return m_vmx.getAHRS().GetRequestedUpdateRate();
    }
  }

  /** Returns the byte count. */
  public int getByteCount() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0;
      }
      return (int) m_vmx.getAHRS().GetByteCount();
    }
  }

  /** Returns the update count. */
  public int getUpdateCount() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0;
      }
      return (int) m_vmx.getAHRS().GetUpdateCount();
    }
  }

  /** Performs the zero yaw operation. */
  public void zeroYaw() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      m_vmx.getAHRS().ZeroYaw();
    }
  }

  /** Performs the reset operation. */
  public void reset() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      m_vmx.getAHRS().Reset();
    }
  }

  /** Resets the displacement. */
  public void resetDisplacement() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      m_vmx.getAHRS().ResetDisplacement();
    }
  }

  /** Performs the stop operation. */
  public void stop() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      m_vmx.getAHRS().Stop();
    }
  }
}
