package frc.robot.subsystems.kicker;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;

public class KickerIOSim implements KickerIO {

  AngularVelocity kickerVelocity = RPM.of(0);

  @Override
  public boolean SetKickerVelocity(AngularVelocity velocity) {
    kickerVelocity = velocity;

    return true;
  }

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    inputs.kickerMotorVelocity = kickerVelocity;
  }
}
