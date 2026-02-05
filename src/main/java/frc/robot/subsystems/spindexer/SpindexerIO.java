package frc.robot.subsystems.spindexer;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {
  default void setVoltage(double volts) {}

  @AutoLog
  class SpindexerIOInputs {
    public double velocityRPM = 0.0;
  }

  default double getVelocity() {
    return 0.0;
  }

  public default void updateInputs(SpindexerIOInputs inputs) {}
}
