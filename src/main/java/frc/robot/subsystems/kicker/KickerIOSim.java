package frc.robot.subsystems.kicker;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;

public class KickerIOSim implements KickerIO {

  AngularVelocity kickerVelocity = RPM.of(0);

  @Override
  public void SetKickerVelocity(AngularVelocity velocity) {
    kickerVelocity = velocity;
  }

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    inputs.kickerMotorVelocity = kickerVelocity;
  }
}
