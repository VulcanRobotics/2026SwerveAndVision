package frc.robot.subsystems.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class ShooterSubsystem extends SubsystemBase {

  ShooterIO io;

  final ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();

  public ShooterSubsystem(ShooterIO newIo) {
    io = newIo;
  }

  public boolean SetShooterVelocity(AngularVelocity velocity) {
    return io.SetShooterVelocity(velocity);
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
    Logger.processInputs("Shooter", shooterInputs);
  }
}
