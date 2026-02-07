package frc.robot.commands;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.intake.IntakeSubsystem;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.gamepieces.GamePieceProjectile;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

public class ShooterCommands {

  public static class ShootParams {
    public Rotation2d shootRotation;
    public LinearVelocity shootVelocity;
  }

  public static Command ShootFuel(SwerveDriveSimulation driveSimulation, IntakeSubsystem intake) {

    return Commands.runOnce(
        () -> {
          Pose2d turretPose =
              driveSimulation
                  .getSimulatedDriveTrainPose()
                  .plus(
                      new Transform2d(
                          Meters.of(0.2), // shooter offset
                          Meters.of(0),
                          new Rotation2d(0)));

          Translation2d hubTarget =
              new Translation2d(
                  Inches.of(182.11), // x - center of hub
                  Inches.of(158.84) // y - center of hub
                  );

          Angle launchAngle = Degrees.of(45.0);

          // Rotation2d targetRotation =
          //    compensatedRotationToTarget(turretPose, hubTarget, launchAngle, driveSimulation);

          // LinearVelocity launchVelocity =
          //     requiredLaunchSpeed(
          //         targetRotation, turretPose, hubTarget, launchAngle, driveSimulation);

          ShootParams shootParams =
              compensatedShootParams(turretPose, hubTarget, launchAngle, driveSimulation);

          Rotation2d targetRotation = shootParams.shootRotation;
          LinearVelocity launchVelocity = shootParams.shootVelocity;

          System.out.println("targetRotation: " + targetRotation.getDegrees());
          System.out.println("targetVelocity: " + launchVelocity);

          if (intake.fuelInIntake() > 0) {
            SimulatedArena.getInstance()
                .addGamePieceProjectile(
                    new RebuiltFuelOnFly(
                        // Obtain robot position from drive simulation
                        driveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                        new Translation2d(Meters.of(0.2), Meters.of(0)),
                        driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                        // new Rotation2d(0),
                        targetRotation,
                        // driveSimulation.getSimulatedDriveTrainPose().getRotation(),
                        Meters.of(0.5),
                        launchVelocity,
                        // MetersPerSecond.of(10.0),
                        launchAngle));
            // Degrees.of(45)));

            intake.removeFuelFromIntake(); // Remove one fuel from intake
          }
        });
  }

  private static Rotation2d rotationToTarget(Pose2d turretPose, Translation2d target) {
    Translation2d delta = target.minus(turretPose.getTranslation()); // vector robot -> target
    return delta.getAngle();
  }

  private static Rotation2d compensatedRotationToTarget(
      Pose2d turretPose,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation) {
    Translation2d delta = target.minus(turretPose.getTranslation()); // vector robot -> target
    ChassisSpeeds chassisField = driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d shooterOffsetRobot = new Translation2d(Meters.of(0.2), Meters.of(0));
    // shooter offset in field frame (meters)
    Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();
    Translation2d rField = shooterOffsetRobot.rotateBy(robotPose.getRotation());

    double vShooterX = vx + (-omega * rField.getY());
    double vShooterY = vy + (omega * rField.getX());

    Rotation2d yawToTarget = delta.getAngle(); // Rotation2d of that vector

    double ux = yawToTarget.getCos();
    double uy = yawToTarget.getSin();

    double theta = launchAngle.in(Radians);
    double g = GamePieceProjectile.GRAVITY;

    double x = delta.getNorm(); // horizontal distance (m)
    Distance heightDiff = Inches.of(72).minus(Meters.of(0.5));
    double y = heightDiff.in(Units.Meters);

    double denom = x * Math.tan(theta) - y;
    if (denom <= 0.0) throw new IllegalArgumentException("No solution at this pitch.");

    double vField = Math.sqrt((g * x * x) / (2.0 * Math.cos(theta) * Math.cos(theta) * denom));
    double vFieldHoriz = vField * Math.cos(theta); // horizontal component magnitude

    // desired FIELD horizontal velocity vector
    double vDesiredFieldX = vFieldHoriz * ux;
    double vDesiredFieldY = vFieldHoriz * uy;

    // required MUZZLE horizontal velocity vector (relative to robot)
    double vMuzzleX = vDesiredFieldX - vShooterX;
    double vMuzzleY = vDesiredFieldY - vShooterY;

    Rotation2d compensatedYaw = new Rotation2d(vMuzzleX, vMuzzleY);
    // double vMuzzleHoriz = Math.hypot(vMuzzleX, vMuzzleY);
    return compensatedYaw;
  }

  private static LinearVelocity requiredLaunchSpeed(
      Rotation2d targetRotation,
      Pose2d turretPose,
      Translation2d target,
      Angle theta,
      SwerveDriveSimulation driveSimulation) {
    double x = turretPose.getTranslation().getDistance(target);
    // Angle theta = Degrees.of(45.0);

    Distance heightDiff = Inches.of(72).minus(Meters.of(0.5));
    double y = heightDiff.in(Units.Meters);

    double t = theta.in(Units.Radians);
    double cos = Math.cos(t);
    double tan = Math.tan(t);

    // maple-sim gravity constant (tuned for their sim)
    double g = GamePieceProjectile.GRAVITY; // m/s^2
    // [oai_citation:2‡shenzhen-robotics-alliance.github.io](https://shenzhen-robotics-alliance.github.io/maple-sim/javadocs/org/ironmaple/simulation/gamepieces/GamePieceProjectile.html)

    double denom = x * tan - y; // must be > 0

    if (denom <= 1e-9) {
      // throw new IllegalArgumentException("No ballistic solution at this angle (x*tan(theta) <=
      // y).");
      return Units.MetersPerSecond.of(1.0);
    }

    double v0 = Math.sqrt((g * x * x) / (2.0 * cos * cos * denom));

    // Rotation2d shotYawField = rotationToTarget(turretPose, target);
    targetRotation = rotationToTarget(turretPose, target);
    Rotation2d shotYawField =
        driveSimulation.getSimulatedDriveTrainPose().getRotation().minus(targetRotation);
    // targetRotation.minus(driveSimulation.getSimulatedDriveTrainPose().getRotation());
    double ux = shotYawField.getCos();
    double uy = shotYawField.getSin();

    ChassisSpeeds chassisSpeedsField =
        driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    // Robot's velocity component along the shot direction (dot product)
    double vAlong =
        chassisSpeedsField.vxMetersPerSecond * ux + chassisSpeedsField.vyMetersPerSecond * uy;

    // Muzzle-relative speed needed so that (muzzle + robot) = field-relative desired
    double muzzleSpeed = Math.max(v0 - vAlong, 0.1);

    return Units.MetersPerSecond.of(muzzleSpeed);
  }

  private static ShootParams compensatedShootParams(
      Pose2d turretPose,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation) {
    Translation2d delta = target.minus(turretPose.getTranslation()); // vector robot -> target
    ChassisSpeeds chassisField = driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d shooterOffsetRobot = new Translation2d(Meters.of(0.2), Meters.of(0));
    // shooter offset in field frame (meters)
    Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();
    Translation2d rField = shooterOffsetRobot.rotateBy(robotPose.getRotation());

    double vShooterX = vx + (-omega * rField.getY());
    double vShooterY = vy + (omega * rField.getX());

    Rotation2d yawToTarget = delta.getAngle(); // Rotation2d of that vector

    double ux = yawToTarget.getCos();
    double uy = yawToTarget.getSin();

    double theta = launchAngle.in(Radians);
    double g = GamePieceProjectile.GRAVITY;

    double x = delta.getNorm(); // horizontal distance (m)
    Distance heightDiff = Inches.of(72).minus(Meters.of(0.5));
    double y = heightDiff.in(Units.Meters);

    double denom = x * Math.tan(theta) - y;
    if (denom <= 0.0) throw new IllegalArgumentException("No solution at this pitch.");

    double vField = Math.sqrt((g * x * x) / (2.0 * Math.cos(theta) * Math.cos(theta) * denom));
    double vFieldHoriz = vField * Math.cos(theta); // horizontal component magnitude

    // desired FIELD horizontal velocity vector
    double vDesiredFieldX = vFieldHoriz * ux;
    double vDesiredFieldY = vFieldHoriz * uy;

    // required MUZZLE horizontal velocity vector (relative to robot)
    double vMuzzleX = vDesiredFieldX - vShooterX;
    double vMuzzleY = vDesiredFieldY - vShooterY;

    Rotation2d compensatedYaw = new Rotation2d(vMuzzleX, vMuzzleY);
    // double vMuzzleHoriz = Math.hypot(vMuzzleX, vMuzzleY);

    Rotation2d shotYawField =
        driveSimulation.getSimulatedDriveTrainPose().getRotation().minus(compensatedYaw);
    // targetRotation.minus(driveSimulation.getSimulatedDriveTrainPose().getRotation());
    double ux2 = shotYawField.getCos();
    double uy2 = shotYawField.getSin();

    // Robot's velocity component along the shot direction (dot product)
    double vAlong = chassisField.vxMetersPerSecond * ux2 + chassisField.vyMetersPerSecond * uy2;

    // Muzzle-relative speed needed so that (muzzle + robot) = field-relative desired
    double muzzleSpeed = Math.max(vField - vAlong, 0.01);

    ShootParams shootParams = new ShootParams();
    shootParams.shootRotation = compensatedYaw;
    // shootParams.shootVelocity = Units.MetersPerSecond.of(muzzleSpeed);
    shootParams.shootVelocity = Units.MetersPerSecond.of(vField);

    return shootParams;
  }
}
