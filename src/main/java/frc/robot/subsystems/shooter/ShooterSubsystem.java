package frc.robot.subsystems.shooter;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.BatteryLogger;
import org.littletonrobotics.junction.Logger;

public class ShooterSubsystem extends SubsystemBase {

  ShooterIO io;

  final ShooterIOInputsAutoLogged shooterInputs = new ShooterIOInputsAutoLogged();

  private final BatteryLogger leaderMotorBatLogger = new BatteryLogger("/Shooter/LeaderMotor");
  private final BatteryLogger followerMotorBatLogger = new BatteryLogger("/Shooter/FollowerMotor");

  public ShooterSubsystem(ShooterIO newIo) {
    io = newIo;
  }

  public boolean SetShooterVelocity(AngularVelocity velocity) {
    return io.SetShooterVelocity(velocity);
  }

  public void StopVelocityCommand() {
    io.StopVelocityCommand();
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

    leaderMotorBatLogger.UpdateCapacityMeasurement(
        shooterInputs.leaderMotorStatorCurrent, shooterInputs.leaderMotorSupplyCurrent);
    followerMotorBatLogger.UpdateCapacityMeasurement(
        shooterInputs.followerMotorStatorCurrent, shooterInputs.followerMotorSupplyCurrent);
  }
}
