package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

  ShooterIO io;

  final ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();

  public ShooterSubsystem(ShooterIO newIo) {
    io = newIo;
  }

  public void SetShooterVelocity(AngularVelocity velocity) {
    io.SetShooterVelocity(velocity);
  }

  public AngularVelocity GetTargetShooterVelocity() {
    return shooterInputs.targetShooterMotorVelocity;
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    io.updateInputs(shooterInputs);

    SmartDashboard.putNumber("Shooter motor velocity", shooterInputs.shooterMotorVelocity.in(RPM));
    SmartDashboard.putNumber(
        "Target shooter motor velocity", shooterInputs.targetShooterMotorVelocity.in(RPM));
  }
}
