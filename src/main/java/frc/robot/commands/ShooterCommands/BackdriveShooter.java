package frc.robot.commands.ShooterCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class BackdriveShooter extends Command {

  ShooterSubsystem shooterSubsystem;

  boolean shooterUpToSpeed = false;

  public BackdriveShooter(ShooterSubsystem shooter) {

    shooterSubsystem = shooter;

    addRequirements(shooter);
  }

  @Override
  public void initialize() {
    shooterUpToSpeed = false;
  }

  @Override
  public void execute() {
    shooterSubsystem.SetShooterVelocity(RPM.of(-500));
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.StopVelocityCommand();
  }
}
