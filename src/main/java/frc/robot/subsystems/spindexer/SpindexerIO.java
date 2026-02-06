package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {

  @AutoLog
  class SpindexerIOInputs {
    public double velocityRPM = 0.0;
  }

  default void updateInputs(SpindexerIOInputs inputs) {}

  default void setVoltage(double volts) {}
}
