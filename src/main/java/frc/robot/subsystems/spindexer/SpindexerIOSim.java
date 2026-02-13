package frc.robot.subsystems.spindexer;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;

public class SpindexerIOSim implements SpindexerIO {
  private AngularVelocity spindexerMotorVelocity = RPM.of(0);

  @Override
  public void SetSpindexerVelocity(AngularVelocity velocity) {
    spindexerMotorVelocity = velocity;
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.spindexerMotorVelocity = spindexerMotorVelocity;
  }
}
