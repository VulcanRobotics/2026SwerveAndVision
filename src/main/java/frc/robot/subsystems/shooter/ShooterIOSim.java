package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;

public class ShooterIOSim implements ShooterIO {
  AngularVelocity shooterMotorVelocity = RPM.of(0);

  @Override
  public void SetShooterVelocity(AngularVelocity velocity) {
    shooterMotorVelocity = velocity;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.shooterMotorVelocity = shooterMotorVelocity;
  }
}
