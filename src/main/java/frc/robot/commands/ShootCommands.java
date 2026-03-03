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
  }

  private static Translation2d turretTranslation2d = new Translation2d(Meters.of(-0.2), Meters.of(-0.2));
  private static Angle hoodAngle = Degrees.of(65);
  private static Translation2d hubTarget = new Translation2d(
                  Inches.of(182.11), // x - center of hub
                  Inches.of(158.84) // y - center of hub
                  );

  public static Command ShootFuel(SwerveDriveSimulation driveSimulation, IntakeSubsystem intake) {

    return Commands.runOnce(
        () -> {
          Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();

          // Angle launchAngle = Degrees.of(65.0);
          Angle launchAngle = hoodAngle;

          // Rotation2d targetRotation =
          //    compensatedRotationToTarget(turretPose, hubTarget, launchAngle, driveSimulation);

          // LinearVelocity launchVelocity =
          //     requiredLaunchSpeed(
          //         targetRotation, turretPose, hubTarget, launchAngle, driveSimulation);

          ShootParams shootParams =
              // compensatedShootParams(turretPose, hubTarget, launchAngle, driveSimulation);
              // compensatedRotationShootParams(turretPose, hubTarget, launchAngle,
              // driveSimulation);
              computeShootParams(robotPose, hubTarget, launchAngle, driveSimulation);
          // simpleShootParams(turretPose, hubTarget, launchAngle);

          Rotation2d targetRotation = shootParams.shootRotation;
          LinearVelocity launchVelocity = shootParams.shootVelocity;

          System.out.println("targetRotation: " + targetRotation.getDegrees());
          System.out.println("targetVelocity: " + launchVelocity);

          if (intake.fuelInIntake() > 0) {
            SimulatedArena.getInstance()
                .addGamePieceProjectile(
                    new RebuiltFuelOnFly(
                        // Obtain robot position from drive simulation
                        // driveSimulation.getSimulatedDriveTrainPose().getTranslation(),
                        robotPose.getTranslation(),
                        // new Translation2d(Meters.of(-0.2), Meters.of(0)),
                        turretTranslation2d,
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

  private static ShootParams computeShootParams(
      Pose2d robotPose2d,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation) {

    double latency = 0.5;
    Pose2d futureRobotPose2d = projectedTurretPose2d(robotPose2d, driveSimulation, latency);
    System.out.println("robotPose:" + robotPose2d);
    System.out.println("futureRobotPose:" + futureRobotPose2d);

    ShootParams shootParams_simple = simpleShootParams(futureRobotPose2d, target, launchAngle);
    Rotation2d simple_yaw = shootParams_simple.shootRotation;
    LinearVelocity simple_velocity = shootParams_simple.shootVelocity;

    // Rotation2d compensatedYaw =
    ShootParams shootParams_compensated =
        compensatedRotation(
            // robotPose2d, target, launchAngle, driveSimulation, simple_yaw, simple_velocity);
            futureRobotPose2d, target, launchAngle, driveSimulation, simple_yaw, simple_velocity);
    /* LinearVelocity compensatedVelocity =
        compensatedVelocity(
            turretPose, target, launchAngle, driveSimulation, compensatedYaw, simple_velocity);

    ShootParams shootParams_compensated = new ShootParams();
    shootParams_compensated.shootRotation = compensatedYaw;
    shootParams_compensated.shootVelocity = compensatedVelocity; */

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
    // Translation2d delta = target.minus(turretPose.getTranslation()); // vector robot -> target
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

    return shootParams;
  }

  // private static Rotation2d compensatedRotation(
  private static ShootParams compensatedRotation(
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

    // Translation2d shooterOffsetRobot = new Translation2d(Meters.of(-0.2), Meters.of(0));
    // Translation2d shooterOffsetRobot = new Translation2d(Meters.of(0), Meters.of(0));
    // shooter offset in field frame (meters)
    // Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();
    // Translation2d rField = shooterOffsetRobot.rotateBy(robotPose.getRotation());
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
    // Translation2d delta = target.minus(turretPose.getTranslation()); // vector robot -> target
    Rotation2d yawToTarget = delta.getAngle(); // Rotation2d of that vector

    double ux = yawToTarget.getCos();
    double uy = yawToTarget.getSin();

    double theta = launchAngle.in(Radians);

    double vFieldHoriz =
        vField.baseUnitMagnitude() * Math.cos(theta); // horizontal component magnitude

    // desired FIELD horizontal velocity vector
    double vDesiredFieldX = vFieldHoriz * ux;
    double vDesiredFieldY = vFieldHoriz * uy;

    // required MUZZLE horizontal velocity vector (relative to robot)
    double vMuzzleX = vDesiredFieldX - vShooterX;
    double vMuzzleY = vDesiredFieldY - vShooterY;

    double vMuzzleHX = vDesiredFieldX - vx;
    double vMuzzleHY = vDesiredFieldY - vy;

    double vMuzzleZ = vField.in(MetersPerSecond) * Math.sin(theta);
    double compensatedMuzzle =
        Math.sqrt(vMuzzleX * vMuzzleX + vMuzzleY * vMuzzleY + vMuzzleZ * vMuzzleZ);
    /* Math.sqrt(
    vDesiredFieldX * vDesiredFieldX
        + vDesiredFieldY * vDesiredFieldY
        + vMuzzleZ * vMuzzleZ);*/

    System.out.println("v_0:" + vField + ", v_c:" + compensatedMuzzle);
    Rotation2d compensatedYaw = new Rotation2d(vMuzzleX, vMuzzleY);
    // return compensatedYaw;

    ShootParams shootParams = new ShootParams();
    shootParams.shootRotation = compensatedYaw;
    shootParams.shootVelocity = Units.MetersPerSecond.of(compensatedMuzzle);

    return shootParams;
  }

  private static LinearVelocity compensatedVelocity(
      Pose2d turretPose,
      Translation2d target,
      Angle launchAngle,
      SwerveDriveSimulation driveSimulation,
      Rotation2d compensatedYawField,
      LinearVelocity vField) {

    // Field-relative x,y components of compensated yaw (firing angle)
    double ux = compensatedYawField.getCos();
    double uy = compensatedYawField.getSin();

    System.out.println("Target yaw:" + compensatedYawField.getDegrees());
    System.out.println("Target yaw u_x:" + ux + ", u_y:" + uy);

    ChassisSpeeds chassisSpeedsField =
        driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    // Robot's velocity component along the shot direction (dot product)
    double vRobotHorizontal =
        chassisSpeedsField.vxMetersPerSecond * ux + chassisSpeedsField.vyMetersPerSecond * uy;

    System.out.println(
        "Robot v_x:"
            + chassisSpeedsField.vxMetersPerSecond
            + ", v_y:"
            + chassisSpeedsField.vyMetersPerSecond
            + ", v_rh:"
            + vRobotHorizontal);

    double theta = launchAngle.in(Radians);
    double compensatedHorizontalVelocity =
        vField.in(MetersPerSecond) * Math.cos(theta) - vRobotHorizontal;

    System.out.println(
        "Shooter horizontal v_h:"
            + vField.in(MetersPerSecond) * Math.cos(theta)
            + ", v_hc:"
            + compensatedHorizontalVelocity);
    // Muzzle-relative speed needed so that (muzzle + robot) = field-relative desired
    // double vRobotAlongLaunchAngle = vRobotHorizontal / Math.cos(theta.in(Radians));
    // double muzzleSpeed = Math.max(vField.in(MetersPerSecond) - vRobotAlongLaunchAngle, 0.1);

    // double muzzleSpeed = Math.max(compensatedHorizontalVelocity / Math.cos(theta), 0.1);
    double verticalShootVelocity = vField.in(MetersPerSecond) * Math.sin(theta);

    double muzzleSpeed =
        Math.sqrt(
            verticalShootVelocity * verticalShootVelocity
                + compensatedHorizontalVelocity * compensatedHorizontalVelocity);
    System.out.println("Shooter v_0:" + vField + ", v_c:" + muzzleSpeed);
    // return vField;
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
