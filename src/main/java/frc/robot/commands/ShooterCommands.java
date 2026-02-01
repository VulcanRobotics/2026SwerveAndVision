package frc.robot.commands;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.IntakeSubsystem;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

public class ShooterCommands {

  public static Command ShootFuel(SwerveDriveSimulation driveSimulation, IntakeSubsystem intake) {

    return Commands.runOnce(
        () -> {
          if (intake.fuelInIntake() > 0) {
            SimulatedArena.getInstance()
                .addGamePieceProjectile(
                    new RebuiltFuelOnFly(
                        // Obtain robot position from drive simulation
                        driveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                        new Translation2d(Meters.of(0.2), Meters.of(0)),
                        driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                        // new Rotation2d(0),
                        driveSimulation.getSimulatedDriveTrainPose().getRotation(),
                        Meters.of(0.3),
                        MetersPerSecond.of(10.0),
                        Degrees.of(45)));

            intake.removeFuelFromIntake(); // Remove one fuel from intake
          }
        });
  }
}
