// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.dio;

/** VMXPiLightTower driver for a 5-pin LED tower on VMXPi DIO channels. */
public class VMXPiLightTower implements AutoCloseable {
  private final VMXPiDigitalOutput m_continuous;
  private final VMXPiDigitalOutput m_red;
  private final VMXPiDigitalOutput m_green;
  private final VMXPiDigitalOutput m_yellow;
  private final VMXPiDigitalOutput m_buzzer;

  /** Creates a new {@link VMXPiLightTower} instance. */
  public VMXPiLightTower(
      int continuousChannel,
      int redChannel,
      int greenChannel,
      int yellowChannel,
      int buzzerChannel) {
    m_continuous = new VMXPiDigitalOutput(continuousChannel);
    m_red = new VMXPiDigitalOutput(redChannel);
    m_green = new VMXPiDigitalOutput(greenChannel);
    m_yellow = new VMXPiDigitalOutput(yellowChannel);
    m_buzzer = new VMXPiDigitalOutput(buzzerChannel);
    m_continuous.set(false);
    m_red.set(false);
    m_green.set(false);
    m_yellow.set(false);
    m_buzzer.set(false);
  }

  /** Sets the continuous. */
  public void setContinuous(boolean value) {
    m_continuous.set(value);
  }

  /** Sets the red. */
  public void setRed(boolean value) {
    m_red.set(value);
  }

  /** Sets the green. */
  public void setGreen(boolean value) {
    m_green.set(value);
  }

  /** Sets the yellow. */
  public void setYellow(boolean value) {
    m_yellow.set(value);
  }

  /** Sets the buzzer. */
  public void setBuzzer(boolean value) {
    m_buzzer.set(value);
  }

  /** Performs the all off operation. */
  public void allOff() {
    m_continuous.set(false);
    m_red.set(false);
    m_green.set(false);
    m_yellow.set(false);
    m_buzzer.set(false);
  }

  /** Closes this object and releases its resources. */
  @Override
  public void close() {
    m_continuous.close();
    m_red.close();
    m_green.close();
    m_yellow.close();
    m_buzzer.close();
  }
}
