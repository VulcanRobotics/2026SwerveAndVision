package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

  ShooterIO io;

  final ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();

  public ShooterSubsystem(ShooterIO newIo) {
    io = newIo;
  }

  public void SetShooterSpeed(double speed) {
    io.SetShooterSpeed(speed);
  }

  public void SetShooterVelocity(double vel) {
    io.SetShooterVelocity(vel);
  }

  public double GetShooterVelocity() {
    return shooterInputs.shooterMotorVelocity;
  }

  @Override
  public void periodic() {
    io.updateInputs(shooterInputs);
  }
}
