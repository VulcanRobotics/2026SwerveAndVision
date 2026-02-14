package frc.robot.commands.ShooterCommands;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

public class SimShootFuel extends Command {

  SwerveDriveSimulation driveSimulation;
  ShooterSubsystem shooterSubsystem;

  public SimShootFuel(ShooterSubsystem shooter, SwerveDriveSimulation driveSim) {
    shooterSubsystem = shooter;

    driveSimulation = driveSim;

    addRequirements(shooter);
  }

  @Override
  public void initialize() {
    AngularVelocity vel = shooterSubsystem.GetTargetShooterVelocity();

    SimulatedArena.getInstance()
        .addGamePieceProjectile(
            new RebuiltFuelOnFly(
                driveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                new Translation2d(Meters.of(0.1), Meters.of(0)),
                driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                driveSimulation.getSimulatedDriveTrainPose().getRotation(),
                Meters.of(0.2),
                MetersPerSecond.of(vel.in(RotationsPerSecond)),
                Degrees.of(45)));
  }
}
