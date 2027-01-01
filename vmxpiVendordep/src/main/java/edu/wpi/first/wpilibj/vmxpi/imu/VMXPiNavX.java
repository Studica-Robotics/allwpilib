// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.imu;

import com.studica.vmx.AHRS;
import com.studica.vmx.BoardYawAxis;
import com.studica.vmx.VMXPi;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NTSendable;
import edu.wpi.first.networktables.NTSendableBuilder;
import edu.wpi.first.util.sendable.SendableRegistry;
import edu.wpi.first.wpilibj.vmxpi.VMXPiRuntime;

/** VMXPiNavX driver for the VMXPi onboard navX-compatible AHRS. */
public class VMXPiNavX implements NTSendable, AutoCloseable {
  /** Navigation board axes. */
  public enum BoardAxis {
    kBoardAxisX,
    kBoardAxisY,
    kBoardAxisZ
  }

  /** Board yaw axis descriptor. */
  @SuppressWarnings("MemberName")
  public static final class BoardYawAxisData {
    /** Board axis. */
    public final BoardAxis boardAxis;

    /** True if the axis points up. */
    public final boolean up;

    /** Performs the board yaw axis data operation. */
    public BoardYawAxisData(BoardAxis boardAxis, boolean up) {
      this.boardAxis = boardAxis;
      this.up = up;
    }
  }

  /** navX communication channel. The VMXPi onboard AHRS is always used. */
  public enum NavXComType {
    kMXP_SPI(4),
    kMXP_UART(1),
    kUSB1(2),
    kUSB2(3),
    kI2C(0);

    private final int m_port;

    NavXComType(int port) {
      m_port = port;
    }

    int getPort() {
      return m_port;
    }
  }

  /** navX update rates. */
  public enum NavXUpdateRate {
    k4Hz(4),
    k5Hz(5),
    k8Hz(8),
    k10Hz(10),
    k20Hz(20),
    k25Hz(25),
    k40Hz(40),
    k50Hz(50),
    k100Hz(100),
    k200Hz(200);

    private final int m_rate;

    NavXUpdateRate(int rate) {
      m_rate = rate;
    }

    int getRate() {
      return m_rate;
    }
  }

  private final VMXPi m_vmx;
  private final NavXComType m_comType;
  private final int m_port;
  private final int m_requestedUpdateRate;
  private volatile double m_angleAdjustment;
  private volatile boolean m_swapAxes;
  private volatile boolean m_invertX;
  private volatile boolean m_invertY;
  private volatile boolean m_invertZ;
  private volatile boolean m_loggingEnabled;
  private volatile boolean m_boardlevelYawReset;

  /** Creates a new {@link VMXPiNavX} instance. */
  public VMXPiNavX() {
    this(NavXComType.kMXP_UART, 50);
  }

  /** Creates a new {@link VMXPiNavX} instance. */
  public VMXPiNavX(NavXComType comType) {
    this(comType, 50);
  }

  /** Creates a new {@link VMXPiNavX} instance. */
  public VMXPiNavX(NavXComType comType, NavXUpdateRate updateRate) {
    this(comType, updateRate.getRate());
  }

  /** Creates a new {@link VMXPiNavX} instance. */
  @SuppressWarnings("this-escape")
  public VMXPiNavX(NavXComType comType, int updateRate) {
    m_vmx = VMXPiRuntime.getVMXPi();
    m_comType = comType;
    m_port = comType.getPort();
    m_requestedUpdateRate = updateRate;
    SendableRegistry.addLW(this, "navX-Sensor", m_port);
  }

  /** Creates a new {@link VMXPiNavX} instance. */
  public VMXPiNavX(NavXUpdateRate updateRate) {
    this(NavXComType.kMXP_UART, updateRate);
  }

  /** Creates a new {@link VMXPiNavX} instance. */
  public VMXPiNavX(int updateRate) {
    this(NavXComType.kMXP_UART, updateRate);
  }

  /** Returns the port. */
  public int getPort() {
    return m_port;
  }

  /** Returns the communication type passed to the constructor. */
  public NavXComType getComType() {
    return m_comType;
  }

  /** Returns whether logging was requested. */
  public boolean isLoggingEnabled() {
    return m_loggingEnabled;
  }

  private AHRS ahrs() {
    return m_vmx.getAHRS();
  }

  /** Returns the pitch. */
  public float getPitch() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetPitch();
    }
  }

  /** Returns the roll. */
  public float getRoll() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRoll();
    }
  }

  /** Returns the yaw. */
  public float getYaw() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetYaw();
    }
  }

  /** Returns the compass heading. */
  public float getCompassHeading() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetCompassHeading();
    }
  }

  /** Returns the rotation 2 d. */
  public Rotation2d getRotation2d() {
    return Rotation2d.fromDegrees(-getAngle());
  }

  /** Returns the rotation 3 d. */
  public Rotation3d getRotation3d() {
    return new Rotation3d(
        new Quaternion(getQuaternionW(), getQuaternionX(), getQuaternionY(), getQuaternionZ()));
  }

  /** Performs the zero yaw operation. */
  public void zeroYaw() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      ahrs().ZeroYaw();
    }
  }

  /** Returns whether calibrating. */
  public boolean isCalibrating() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return ahrs().IsCalibrating();
    }
  }

  /** Returns whether connected. */
  public boolean isConnected() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return ahrs().IsConnected();
    }
  }

  /** Performs the reset operation. */
  public void reset() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      ahrs().Reset();
    }
  }

  /** Returns the last sensor timestamp. */
  public long getLastSensorTimestamp() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0L;
      }
      return ahrs().GetLastSensorTimestamp();
    }
  }

  /** Returns the world linear accel x. */
  public float getWorldLinearAccelX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetWorldLinearAccelX();
    }
  }

  /** Returns the world linear accel y. */
  public float getWorldLinearAccelY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetWorldLinearAccelY();
    }
  }

  /** Returns the world linear accel z. */
  public float getWorldLinearAccelZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetWorldLinearAccelZ();
    }
  }

  /** Configures the velocity. */
  public void configureVelocity(
      boolean swapAxes, boolean invertX, boolean invertY, boolean invertZ) {
    m_swapAxes = swapAxes;
    m_invertX = invertX;
    m_invertY = invertY;
    m_invertZ = invertZ;
  }

  /** Returns the velocity x. */
  public float getVelocityX() {
    float[] velocity = velocityXY();
    return m_invertX ? -velocity[0] : velocity[0];
  }

  /** Returns the velocity y. */
  public float getVelocityY() {
    float[] velocity = velocityXY();
    return m_invertY ? -velocity[1] : velocity[1];
  }

  private float[] velocityXY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return new float[] {0.0f, 0.0f};
      }
      float vx = ahrs().GetVelocityX();
      float vy = ahrs().GetVelocityY();
      if (m_swapAxes) {
        float tmp = vx;
        vx = vy;
        vy = tmp;
      }
      return new float[] {vx, vy};
    }
  }

  /** Returns the velocity z. */
  public float getVelocityZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      float vz = ahrs().GetVelocityZ();
      return m_invertZ ? -vz : vz;
    }
  }

  /** Returns the displacement x. */
  public float getDisplacementX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetDisplacementX();
    }
  }

  /** Returns the displacement y. */
  public float getDisplacementY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetDisplacementY();
    }
  }

  /** Returns the displacement z. */
  public float getDisplacementZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetDisplacementZ();
    }
  }

  /** Returns the robot centric velocity x. */
  public float getRobotCentricVelocityX() {
    double yaw = Math.toRadians(getYaw());
    return (float) (Math.cos(yaw) * getVelocityX() + Math.sin(yaw) * getVelocityY());
  }

  /** Returns the robot centric velocity y. */
  public float getRobotCentricVelocityY() {
    double yaw = Math.toRadians(getYaw());
    return (float) (-Math.sin(yaw) * getVelocityX() + Math.cos(yaw) * getVelocityY());
  }

  /** Returns the robot centric velocity z. */
  public float getRobotCentricVelocityZ() {
    return getVelocityZ();
  }

  /** Returns the angle. */
  public double getAngle() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return m_angleAdjustment;
      }
      return ahrs().GetAngle() + m_angleAdjustment;
    }
  }

  /** Returns the rate. */
  public double getRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0;
      }
      return ahrs().GetRate();
    }
  }

  /** Sets the angle adjustment. */
  public void setAngleAdjustment(double angle) {
    m_angleAdjustment = angle;
  }

  /** Returns the angle adjustment. */
  public double getAngleAdjustment() {
    return m_angleAdjustment;
  }

  /** Returns the raw gyro x. */
  public float getRawGyroX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawGyroX();
    }
  }

  /** Returns the raw gyro y. */
  public float getRawGyroY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawGyroY();
    }
  }

  /** Returns the raw gyro z. */
  public float getRawGyroZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawGyroZ();
    }
  }

  /** Returns the raw accel x. */
  public float getRawAccelX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawAccelX();
    }
  }

  /** Returns the raw accel y. */
  public float getRawAccelY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawAccelY();
    }
  }

  /** Returns the raw accel z. */
  public float getRawAccelZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawAccelZ();
    }
  }

  /** Returns the raw mag x. */
  public float getRawMagX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawMagX();
    }
  }

  /** Returns the raw mag y. */
  public float getRawMagY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawMagY();
    }
  }

  /** Returns the raw mag z. */
  public float getRawMagZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetRawMagZ();
    }
  }

  /** Returns the barometric pressure. */
  public float getBarometricPressure() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetBarometricPressure();
    }
  }

  /** Returns the altitude. */
  public float getAltitude() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetAltitude();
    }
  }

  /** Returns whether altitude valid. */
  public boolean isAltitudeValid() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return ahrs().IsAltitudeValid();
    }
  }

  /** Returns the fused heading. */
  public float getFusedHeading() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetFusedHeading();
    }
  }

  /** Returns whether magnetic disturbance. */
  public boolean isMagneticDisturbance() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return ahrs().IsMagneticDisturbance();
    }
  }

  /** Returns whether magnetometer calibrated. */
  public boolean isMagnetometerCalibrated() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return false;
      }
      return ahrs().IsMagnetometerCalibrated();
    }
  }

  /** Returns the quaternion w. */
  public float getQuaternionW() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetQuaternionW();
    }
  }

  /** Returns the quaternion x. */
  public float getQuaternionX() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetQuaternionX();
    }
  }

  /** Returns the quaternion y. */
  public float getQuaternionY() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetQuaternionY();
    }
  }

  /** Returns the quaternion z. */
  public float getQuaternionZ() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0.0f;
      }
      return ahrs().GetQuaternionZ();
    }
  }

  /** Resets the displacement. */
  public void resetDisplacement() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      ahrs().ResetDisplacement();
    }
  }

  /** Updates the displacement. */
  public void updateDisplacement(float accelXG, float accelYG, int updateRateHz, boolean isMoving) {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return;
      }
      ahrs().UpdateDisplacement(accelXG, accelYG, updateRateHz, isMoving);
    }
  }

  /** Enables the logging. */
  public void enableLogging(boolean enable) {
    m_loggingEnabled = enable;
  }

  /** Enables the boardlevel yaw reset. */
  public void enableBoardlevelYawReset(boolean enable) {
    m_boardlevelYawReset = enable;
  }

  /** Returns whether boardlevel yaw reset enabled. */
  public boolean isBoardlevelYawResetEnabled() {
    return m_boardlevelYawReset;
  }

  /** Returns the gyro full scale range dps. */
  public int getGyroFullScaleRangeDPS() {
    return 2000;
  }

  /** Returns the accel full scale range g. */
  public int getAccelFullScaleRangeG() {
    return 2;
  }

  /** Returns the board yaw axis. */
  public BoardYawAxisData getBoardYawAxis() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return new BoardYawAxisData(BoardAxis.kBoardAxisX, false);
      }
      BoardYawAxis axis = ahrs().GetBoardYawAxis();
      try {
        int value = axis.getBoard_axis().swigValue();
        BoardAxis boardAxis = BoardAxis.kBoardAxisX;
        if (value == com.studica.vmx.BoardAxis.kBoardAxisY.swigValue()) {
          boardAxis = BoardAxis.kBoardAxisY;
        } else if (value == com.studica.vmx.BoardAxis.kBoardAxisZ.swigValue()) {
          boardAxis = BoardAxis.kBoardAxisZ;
        }
        return new BoardYawAxisData(boardAxis, axis.getUp());
      } finally {
        axis.delete();
      }
    }
  }

  /** Returns the firmware version. */
  public String getFirmwareVersion() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return "";
      }
      return ahrs().GetFirmwareVersion();
    }
  }

  /** Returns the actual update rate. */
  public int getActualUpdateRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return 0;
      }
      return ahrs().GetActualUpdateRate();
    }
  }

  /** Returns the requested update rate. */
  public int getRequestedUpdateRate() {
    synchronized (VMXPiRuntime.getLock()) {
      if (m_vmx == null || !m_vmx.IsOpen()) {
        return m_requestedUpdateRate;
      }
      int rate = ahrs().GetRequestedUpdateRate();
      return rate > 0 ? rate : m_requestedUpdateRate;
    }
  }

  /** Performs the init sendable operation. */
  @Override
  public void initSendable(NTSendableBuilder builder) {
    builder.setSmartDashboardType("Gyro");
    builder.addDoubleProperty("Value", this::getYaw, null);
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    SendableRegistry.remove(this);
  }
}
