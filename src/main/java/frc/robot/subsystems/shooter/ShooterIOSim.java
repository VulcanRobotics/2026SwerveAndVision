package frc.robot.subsystems.shooter;

public class ShooterIOSim implements ShooterIO {
  double shooterMotorSpeed = 0.0;
  double shooterMotorVelocity = 0.0;

  @Override
  public void SetShooterSpeed(double speed) {
    shooterMotorSpeed = speed;
  }

  @Override
  public void SetShooterVelocity(double vel) {
    shooterMotorVelocity = vel;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.shooterMotorSpeed = shooterMotorSpeed;
    inputs.shooterMotorVelocity = shooterMotorVelocity;
  }
}
