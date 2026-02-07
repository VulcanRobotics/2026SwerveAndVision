package frc.robot.subsystems.spindexer;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {

  @AutoLog
  class SpindexerIOInputs {
    public AngularVelocity spindexerMotorVelocity = RPM.of(0);
  }

  default void updateInputs(SpindexerIOInputs inputs) {}

  default void SetSpindexerVelocity(AngularVelocity velocity) {}
}
