package frc.robot.commands.ShooterCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ShooterUpToSpeed extends Command {

  ShooterSubsystem shooterSubsystem;
  KickerSubsystem kickerSubsystem;

  public LoggedNetworkNumber shooterTargetVelocity =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/targetVelocity", 3000);
  LoggedNetworkNumber kickerVelocity =
      new LoggedNetworkNumber(
          "/Tuning/Kicker/KickerMotor/TargetVelocity", Constants.Kicker.kKickerVelocity.in(RPM));

  public ShooterUpToSpeed(KickerSubsystem kicker, ShooterSubsystem shooter) {

    shooterSubsystem = shooter;
    kickerSubsystem = kicker;

    addRequirements(kicker, shooter);
  }

  @Override
  public void execute() {
    shooterSubsystem.SetShooterVelocity(RPM.of(shooterTargetVelocity.get()));
    kickerSubsystem.SetKickerVelocity(RPM.of(kickerVelocity.get()));
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.SetShooterVelocity(RPM.of(0));
    kickerSubsystem.SetKickerVelocity(RPM.of(0));
  }
}
