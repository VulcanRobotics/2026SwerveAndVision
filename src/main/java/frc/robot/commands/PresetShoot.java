package frc.robot.commands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;

public class PresetShoot extends Command {

  ShooterSubsystem shooterSubsystem;
  TurretSubsystem turretSubsystem;
  KickerSubsystem kickerSubsystem;

  AngularVelocity shooterVelocity;
  Angle turretAngle;

  public PresetShoot(
      ShooterSubsystem shooter,
      KickerSubsystem kicker,
      TurretSubsystem turret,
      AngularVelocity vel,
      Angle angle) {
    shooterSubsystem = shooter;
    turretSubsystem = turret;
    kickerSubsystem = kicker;

    shooterVelocity = vel;
    turretAngle = angle;

    addRequirements(shooter, turret);
  }

  @Override
  public void initialize() {
    turretSubsystem.ResetTurretController();
  }

  @Override
  public void execute() {
    shooterSubsystem.SetShooterVelocity(shooterVelocity);
    kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity);
    turretSubsystem.SetTurretAngle(turretAngle);
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.SetShooterVelocity(RPM.of(0));
    kickerSubsystem.SetKickerVelocity(RPM.of(0));
  }
}
