package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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

  public double GetTargetShooterVelocity() {
    return shooterInputs.targetShooterMotorVelocity;
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    io.updateInputs(shooterInputs);

    SmartDashboard.putNumber("Shooter motor velocity", -shooterInputs.shooterMotorVelocity * 60);
    SmartDashboard.putNumber(
        "Target shooter motor velocity", shooterInputs.targetShooterMotorVelocity);
  }
}
