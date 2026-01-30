package frc.robot.commands.ShooterCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.ShooterSubsystem;


public class ShooterUpToSpeed extends Command {

    ShooterSubsystem shooterSubsystem;

    public ShooterUpToSpeed(ShooterSubsystem shooter) {

        shooterSubsystem = shooter;

        addRequirements(shooter);
    }

    @Override
    public void execute() {
        shooterSubsystem.SetShooterVelocity(3000);
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.SetShooterSpeed(0);
    }

}