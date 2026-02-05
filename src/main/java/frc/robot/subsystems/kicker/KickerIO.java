package frc.robot.subsystems.kicker;

import org.littletonrobotics.junction.AutoLog;

public interface KickerIO {

  @AutoLog
  class KickerIOInputs {
    public double velocityRPM = 0.0;
  }

  default void updateInputs(KickerIOInputs inputs) {}

  default void setVoltage(double volts) {}
}
