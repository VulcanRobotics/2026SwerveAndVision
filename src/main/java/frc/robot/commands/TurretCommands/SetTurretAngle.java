package frc.robot.commands.TurretCommands;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.TurretSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class SetTurretAngle extends Command {

  TurretSubsystem turretSubsystem;

  LoggedNetworkNumber targetVelocity = new LoggedNetworkNumber("/Tuning/Turret/TargetAngle", 90);

  boolean reachedTarget = false;

  public SetTurretAngle(TurretSubsystem turret) {
    turretSubsystem = turret;

    addRequirements(turret);
  }

  @Override
  public void initialize() {
    reachedTarget = false;
  }

  @Override
  public void execute() {
    reachedTarget = turretSubsystem.SetTurretAngle(Degrees.of(targetVelocity.get()));
  }

  @Override
  public boolean isFinished() {
    return reachedTarget;
  }

  @Override
  public void end(boolean interrupted) {
    turretSubsystem.SetTurretMotorSpeed(0);
  }
}
