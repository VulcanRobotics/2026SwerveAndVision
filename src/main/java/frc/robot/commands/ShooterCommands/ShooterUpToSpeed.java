package frc.robot.commands.ShooterCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ShooterUpToSpeed extends Command {

  ShooterSubsystem shooterSubsystem;

  public LoggedNetworkNumber shooterTargetVelocity =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/targetVelocity", 3000);

  public ShooterUpToSpeed(ShooterSubsystem shooter) {

    shooterSubsystem = shooter;

    addRequirements(shooter);
  }

  @Override
  public void execute() {
    shooterSubsystem.SetShooterVelocity(shooterTargetVelocity.get());
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.SetShooterSpeed(0);
  }
}
