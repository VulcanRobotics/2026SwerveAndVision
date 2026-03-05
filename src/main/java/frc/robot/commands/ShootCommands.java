package frc.robot.commands;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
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

public class ShootCommands {

  public static class ShootParams {
    public Rotation2d shootRotation;
    public LinearVelocity shootVelocity;
    public Angle launchAngle;
  }

  private static Translation2d turretTranslation2d =
      new Translation2d(Meters.of(-0.2), Meters.of(-0.2));
  private static Angle hoodAngle = Degrees.of(65);
  private static Translation2d hubTarget =
      new Translation2d(
          Inches.of(182.11), // x - center of hub
          Inches.of(158.84) // y - center of hub
          );

  public static Command ShootFuel(SwerveDriveSimulation driveSimulation, IntakeSubsystem intake) {

    return Commands.runOnce(
        () -> {
          Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();

          ShootParams shootParams =
              computeShootParams(robotPose, hubTarget, hoodAngle, driveSimulation);

          Rotation2d targetRotation = shootParams.shootRotation;
          LinearVelocity launchVelocity = shootParams.shootVelocity;
          Angle compensatedAngle = shootParams.launchAngle;
          // System.out.println("targetRotation: " + targetRotation.getDegrees());
          // System.out.println("targetVelocity: " + launchVelocity);

          if (intake.fuelInIntake() > 0) {
            SimulatedArena.getInstance()
                .addGamePieceProjectile(
                    new RebuiltFuelOnFly(
                        robotPose.getTranslation(),
                        turretTranslation2d,
                        driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
                        targetRotation,
                        Meters.of(0.5), // initial launch height
                        launchVelocity,
                        compensatedAngle));
            // hoodAngle));

            intake.removeFuelFromIntake(); // Remove one fuel from intake
          }
        });
  }

  private static ShootParams computeShootParams(
      Pose2d robotPose2d,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation) {

    double latency = 0.02; // In seconds... this needs to be tuned

    Pose2d futureRobotPose2d = projectedTurretPose2d(robotPose2d, driveSimulation, latency);
    System.out.println("robotPose:" + robotPose2d);
    System.out.println("futureRobotPose:" + futureRobotPose2d);

    ShootParams shootParams_simple = simpleShootParams(futureRobotPose2d, target, launchAngle);
    Rotation2d simple_yaw = shootParams_simple.shootRotation;
    LinearVelocity simple_velocity = shootParams_simple.shootVelocity;

    ShootParams shootParams_compensated =
        motionCompensatedShootParams(
            futureRobotPose2d, target, launchAngle, driveSimulation, simple_yaw, simple_velocity);

    return shootParams_compensated;
  }

  private static Pose2d projectedTurretPose2d(
      Pose2d robotPose2d, SwerveDriveSimulation driveSimulation, double latency) {
    ChassisSpeeds chassisField = driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d futureRobotPosition =
        robotPose2d.getTranslation().plus(new Translation2d(vx, vy).times(latency));

    Rotation2d projectedRotation = new Rotation2d(omega * latency);
    Rotation2d futureRobotRotation = robotPose2d.getRotation().plus(projectedRotation);

    return new Pose2d(futureRobotPosition, futureRobotRotation);
  }

  private static ShootParams simpleShootParams(
      Pose2d robotPose, Translation2d target, Angle launchAngle) {

    Translation2d turretTranslation2dFieldRelative =
        turretTranslation2d.rotateBy(robotPose.getRotation());

    Translation2d turretTranslation =
        robotPose.getTranslation().plus(turretTranslation2dFieldRelative);

    Translation2d delta = target.minus(turretTranslation); // vector robot -> target

    Rotation2d yawField = delta.getAngle(); // Rotation2d of that vector

    double theta = launchAngle.in(Radians);
    double g = GamePieceProjectile.GRAVITY;

    double x = delta.getNorm(); // horizontal distance (m)
    Distance heightDiff = Inches.of(72).minus(Meters.of(0.5));
    double y = heightDiff.in(Units.Meters);

    double denom = x * Math.tan(theta) - y;
    if (denom <= 0.0) throw new IllegalArgumentException("No solution at this pitch.");

    double vField = Math.sqrt((g * x * x) / (2.0 * Math.cos(theta) * Math.cos(theta) * denom));

    ShootParams shootParams = new ShootParams();
    shootParams.shootRotation = yawField;
    shootParams.shootVelocity = Units.MetersPerSecond.of(vField);
    shootParams.launchAngle = launchAngle;

    return shootParams;
  }

  private static ShootParams motionCompensatedShootParams(
      Pose2d futureRobotPose,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation,
      Rotation2d yawField,
      LinearVelocity vField) {

    ChassisSpeeds chassisField = driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d turretTranslation2dFieldRelative =
        turretTranslation2d.rotateBy(futureRobotPose.getRotation());

    // Cross-product to account for robot rotation and turret offset from center
    double vShooterX = vx + (-omega * turretTranslation2dFieldRelative.getY());
    double vShooterY = vy + (omega * turretTranslation2dFieldRelative.getX());

    Translation2d delta =
        target.minus(
            futureRobotPose
                .getTranslation()
                .plus(turretTranslation2dFieldRelative)); // vector robot -> target

    Rotation2d yawToTarget = delta.getAngle(); // Rotation2d of that vector

    double ux = yawToTarget.getCos(); // x-component unit vector (field relative)
    double uy = yawToTarget.getSin(); // y-component unit vecotr (field relative)

    double theta = launchAngle.in(Radians);

    double vFieldHoriz =
        vField.baseUnitMagnitude()
            * Math.cos(theta); // horizontal shot velocity magnitude (in direction of shot)

    // desired FIELD horizontal velocity vector
    double vDesiredFieldX = vFieldHoriz * ux; // x-component of shot velocity
    double vDesiredFieldY = vFieldHoriz * uy; // y-component of shot velocity

    // required MUZZLE horizontal velocity vector (relative to robot)
    double vMuzzleX = vDesiredFieldX - vShooterX; // subtract x-component of robot shooter velocity
    double vMuzzleY = vDesiredFieldY - vShooterY; // subtract y-component of robot shooter velocity

    double vMuzzleH = Math.sqrt(vMuzzleX * vMuzzleX + vMuzzleY * vMuzzleY);
    double vMuzzleZ =
        vField.in(MetersPerSecond) * Math.sin(theta); // z-component (vertical) of shot velocity
    // vMuzzleH * Math.tan(theta);

    // Overall compensated shot velocity (magnitude over x, y, and z)
    double compensatedMuzzle =
        Math.sqrt(vMuzzleX * vMuzzleX + vMuzzleY * vMuzzleY + vMuzzleZ * vMuzzleZ);

    System.out.println("v_0:" + vField + ", v_c:" + compensatedMuzzle);

    // Compensated shot direction (yaw) for robot movement
    Rotation2d compensatedYaw = new Rotation2d(vMuzzleX, vMuzzleY);
    double compensatedLaunchAngle = Math.atan2(vMuzzleZ, vMuzzleH);

    ShootParams shootParams = new ShootParams();
    shootParams.shootRotation = compensatedYaw;
    shootParams.shootVelocity = Units.MetersPerSecond.of(compensatedMuzzle);
    shootParams.launchAngle = Units.Radians.of(compensatedLaunchAngle);

    return shootParams;
  }
}
