package frc.robot.commands.ShooterCommands;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.util.interpolatingMap.InterpolatingDouble;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ShootOnTheMove extends Command {

  public static class ShootParams {
    public Boolean shotFeasible = true;
    public Rotation2d shootRotation;
    public LinearVelocity shootVelocity;
    public Angle launchAngle;
    public Distance effectiveDistance;
  }

  private static Translation2d turretTranslation2d =
      new Translation2d(Meters.of(-0.2), Meters.of(-0.2)); // Needs to be updated from CAD

  private static Angle hoodAngle = Degrees.of(75.0); // Measured from videos
  private static Translation2d hubTargetBlue =
      new Translation2d(
          Inches.of(182.11), // x - center of hub
          Inches.of(158.84) // y - center of hub
          );
  private static Translation2d hubTargetRed =
      new Translation2d(
          Inches.of(469.11), // x - center of hub
          Inches.of(158.84) // y - center of hub
          );

  public LoggedNetworkNumber shooterTargetVelocity =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/targetVelocity", 3000);
  public LoggedNetworkNumber kickerVelocity =
      new LoggedNetworkNumber(
          "/Tuning/Kicker/KickerMotor/TargetVelocity", Constants.Kicker.kKickerVelocity.in(RPM));

  ShooterSubsystem shooterSubsystem;
  KickerSubsystem kickerSubsystem;
  Drive robotDrive;
  TurretSubsystem turretSubsystem;

  // public static Command ShootOnMove(Drive robotDrive) {
  public ShootOnTheMove(
      Drive drive, KickerSubsystem kicker, ShooterSubsystem shooter, TurretSubsystem turret) {
    robotDrive = drive;
    kickerSubsystem = kicker;
    shooterSubsystem = shooter;
    turretSubsystem = turret;

    // addRequirements(drive, kicker, shooter, turret);
    addRequirements(kicker, shooter, turret);

    // Logger.recordOutput("Shooter/turretAngleRaw", 0);
    // Logger.recordOutput("Shooter/turretAngle", 0);
    // Logger.recordOutput("Shooter/effectiveDistance", 0);
  }

  @Override
  public void initialize() {
    turretSubsystem.ResetTurretController();

    // shooterUpToSpeed = false;
    // turretAtAngle = false;
    // hoodAtAngle = false;
  }

  @Override
  public void execute() {
    Pose2d robotPose = robotDrive.getPose();

    Translation2d hubTarget;
    if (DriverStation.getAlliance().get() == Alliance.Blue) {
      hubTarget = hubTargetBlue;
    } else {
      hubTarget = hubTargetRed;
    }

    ShootParams shootParams = computeShootParams(robotPose, hubTarget, hoodAngle, robotDrive);

    // The ShootParams include both the turret yaw (field relative) and
    // the "effective" distance to the hub, after robot motion compenstation.
    // Use these to aim the turret and compute the RPM for the shooter
    Rotation2d turretRotation = shootParams.shootRotation;
    Distance effectiveDistance = shootParams.effectiveDistance;

    double shooterVelocity =
        Constants.shooterMapOne
            .getInterpolated(new InterpolatingDouble(effectiveDistance.in(Meters)))
            .rpm();

    // Translation2d turretPosition =
    //     futurePos.plus(Constants.Turret.turretOffset.rotateBy(robotRotation));

    // Translation2d toTarget = targetingParams.targetPosition.minus(turretPosition);
    // double distance = toTarget.getNorm();
    // Translation2d targetDirection = toTarget.div(distance);

    // double turretAngle =
    //     (turretRotation.getAngle().getMeasure().minus(robotRotation.getMeasure()).in(Degrees)
    //             + Constants.Turret.turretRotationOffset
    //             + 360)
    //         % 360;

    Rotation2d rotationDifference = turretRotation.minus(robotPose.getRotation());
    double turretAngle =
        (rotationDifference.getDegrees() + Constants.Turret.turretRotationOffset + 360) % 360;

    Logger.recordOutput("Shooter/turretAngleRaw", rotationDifference.getDegrees());
    Logger.recordOutput("Shooter/turretAngle", turretAngle);

    Logger.recordOutput("Shooter/effectiveDistance", effectiveDistance.in(Meters));

    if (Constants.currentMode == Constants.Mode.SIM) {
      // Rotation2d targetRotation = shootParams.shootRotation;
      // LinearVelocity launchVelocity = shootParams.shootVelocity;
      // Angle compensatedAngle = shootParams.launchAngle;
      // System.out.println("targetRotation: " + targetRotation.getDegrees());
      // System.out.println("targetVelocity: " + launchVelocity);

      // public static Command ShootFuel(SwerveDriveSimulation driveSimulation, IntakeSubsystem
      // intake) {

      // return Commands.runOnce(
      //     () -> {
      //       Pose2d robotPose = driveSimulation.getSimulatedDriveTrainPose();

      ChassisSpeeds currentChassisSpeeds = robotDrive.getChassisSpeeds();

      SimulatedArena.getInstance()
          .addGamePieceProjectile(
              new RebuiltFuelOnFly(
                  robotPose.getTranslation(),
                  Constants.Turret.turretOffset,
                  currentChassisSpeeds,
                  turretRotation,
                  Meters.of(0.5),
                  shootParams.shootVelocity,
                  shootParams.launchAngle));
      /* new RebuiltFuelOnFly(
      robotPose.getTranslation(),
      // turretTranslation2d,
      Constants.Turret.turretOffset,
      // driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative(),
      // robotDrive.getChassisSpeeds(),
      currentChassisSpeeds,
      // targetRotation,
      turretAngle,
      Meters.of(0.5), // initial launch height
      // launchVelocity,
      shootParams.shootVelocity,
      shootParams.launchAngle)); */
      // compensatedAngle));
    } else {
      shooterSubsystem.SetShooterVelocity(RPM.of(shooterVelocity));
      kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity);

      turretSubsystem.SetTurretAngle(Degrees.of(turretAngle));
    }

    // These are also available, but not needed
    // LinearVelocity launchVelocity = shootParams.shootVelocity;
    // Angle compensatedAngle = shootParams.launchAngle;
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.SetShooterVelocity(RPM.of(0));
    kickerSubsystem.SetKickerVelocity(RPM.of(0));
    turretSubsystem.SetTurretMotorSpeed(0);
  }

  // Private methods for computing the physics model for projectile motion,
  // including compensating for a robot in motion.

  private ShootParams computeShootParams(
      Pose2d robotPose2d, Translation2d target, Angle launchAngle, Drive robotDrive) {

    double latency = 0.02; // In seconds... this needs to be tuned

    Pose2d futureRobotPose2d = projectedTurretPose2d(robotPose2d, robotDrive, latency);
    // System.out.println("robotPose:" + robotPose2d);
    // System.out.println("futureRobotPose:" + futureRobotPose2d);
    Logger.recordOutput("Shooter/robotPose", robotPose2d);
    Logger.recordOutput("Shooter/futureRobotPose", futureRobotPose2d);

    ShootParams shootParams_simple = simpleShootParams(futureRobotPose2d, target, launchAngle);
    Rotation2d simple_yaw = shootParams_simple.shootRotation;
    LinearVelocity simple_velocity = shootParams_simple.shootVelocity;

    // Two options: Variable launch angle or fixed angle
    ShootParams shootParams_compensated =
        // motionCompensatedVariableAngleShootParams(
        motionCompensatedFixedAngleShootParams(
            futureRobotPose2d, target, launchAngle, robotDrive, simple_yaw, simple_velocity);

    return shootParams_compensated;
  }

  private Pose2d projectedTurretPose2d(Pose2d robotPose2d, Drive robotDrive, double latency) {
    ChassisSpeeds chassisField = robotDrive.getChassisSpeeds();
    // driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d futureRobotPosition =
        robotPose2d.getTranslation().plus(new Translation2d(vx, vy).times(latency));

    Rotation2d projectedRotation = new Rotation2d(omega * latency);
    Rotation2d futureRobotRotation = robotPose2d.getRotation().plus(projectedRotation);

    return new Pose2d(futureRobotPosition, futureRobotRotation);
  }

  private ShootParams simpleShootParams(Pose2d robotPose, Translation2d target, Angle launchAngle) {

    // From TargetPosition.java...
    // Translation2d turretPosition =
    //     futurePos.plus(Constants.Turret.turretOffset.rotateBy(robotRotation));

    // Previous translation computation...
    // Translation2d turretTranslation2dFieldRelative =
    // turretTranslation2d.rotateBy(robotPose.getRotation());

    Translation2d turretTranslation =
        // robotPose.getTranslation().plus(turretTranslation2dFieldRelative);
        robotPose
            .getTranslation()
            .plus(Constants.Turret.turretOffset.rotateBy(robotPose.getRotation()));

    Translation2d delta = target.minus(turretTranslation); // vector robot -> target

    Rotation2d yawField = delta.getAngle(); // Rotation2d of that vector

    double theta = launchAngle.in(Radians);
    double g = 9.80665; // meters per second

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
    shootParams.effectiveDistance = Meters.of(x);

    return shootParams;
  }

  private ShootParams motionCompensatedVariableAngleShootParams(
      Pose2d futureRobotPose,
      Translation2d target,
      Angle launchAngle,
      Drive robotDrive,
      Rotation2d yawField,
      LinearVelocity vField) {

    ChassisSpeeds chassisField = robotDrive.getChassisSpeeds();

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

  private ShootParams motionCompensatedFixedAngleShootParams(
      Pose2d futureRobotPose,
      Translation2d target,
      Angle launchAngle,
      Drive robotDrive,
      Rotation2d yawField,
      LinearVelocity vField) {

    ChassisSpeeds chassisField = robotDrive.getChassisSpeeds();
    // driveSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();

    double vx = chassisField.vxMetersPerSecond;
    double vy = chassisField.vyMetersPerSecond;
    double omega = chassisField.omegaRadiansPerSecond;

    Translation2d turretTranslation2dFieldRelative =
        turretTranslation2d.rotateBy(futureRobotPose.getRotation());

    // Cross-product to account for robot rotation and turret offset from center
    vx += (-omega * turretTranslation2dFieldRelative.getY());
    vy += (omega * turretTranslation2dFieldRelative.getX());

    Translation2d delta =
        target.minus(
            futureRobotPose
                .getTranslation()
                .plus(turretTranslation2dFieldRelative)); // vector robot -> target

    // final double r2 = delta.getSquaredNorm();
    final double rx = delta.getX();
    final double ry = delta.getY();
    final double r2 = rx * rx + ry * ry;
    // System.out.println("r2:" + r2 + ", norm:" + delta.getSquaredNorm());

    final double v2 = vx * vx + vy * vy;
    final double rv = rx * vx + ry * vy;

    final double theta = launchAngle.in(Radians);
    final double sin = Math.sin(theta);
    final double cos = Math.cos(theta);
    final double cot = cos / sin;
    final double g = 9.80665;

    // Vertical delta: Shooter
    Distance deltaZ = Inches.of(72).minus(Meters.of(0.5));
    double y = deltaZ.in(Units.Meters);

    // The time-of-flight quartic (only t^4, t^2, t^1, t^0 terms):
    // 0.25*c^2*g^2*t^4 + (c^2*y*g - v^2)*t^2 + 2*(r·v)*t + (c^2*y^2 - |r|^2) = 0
    // Let: A4 t^4 + A2 t^2 + A1 t + A0 = 0
    final double A4 = 0.25 * cot * cot * g * g;
    final double A2 = (cot * cot * y * g) - v2;
    final double A1 = 2.0 * rv;
    final double A0 = (cot * cot * y * y) - r2;

    // System.out.println("A4:" + A4 + ", A2:" + A2 + ", A1:" + A1 + ", A0:" + A0);

    double t_flight = computeTimeOfFlight(A4, A2, A1, A0);
    // System.out.println("t_flight: " + t_flight);

    // Compute the required field XY velocity and then muzzle XY by subtracting robot velocity.
    final double vNeededX = rx / t_flight;
    final double vNeededY = ry / t_flight;
    final double vMuzzleX = vNeededX - vx;
    final double vMuzzleY = vNeededY - vy;

    // Launch speed from vertical motion:
    // y = v0*sin*t - 0.5*g*t^2  =>  v0 = (y + 0.5*g*t^2) / (sin*t)
    final double v0 = (y + 0.5 * g * t_flight * t_flight) / (sin * t_flight);

    final double vHorizontal = Math.sqrt(vMuzzleX * vMuzzleX + vMuzzleY * vMuzzleY);
    final double effectiveShotDistance = vHorizontal * t_flight;

    // Compensated shot direction (yaw) for robot movement
    Rotation2d compensatedYaw = new Rotation2d(vMuzzleX, vMuzzleY);

    ShootParams shootParams = new ShootParams();

    if (!(v0 > 0.0) || !Double.isFinite(v0)) {
      // return new ShotSolution(false, new Rotation2d(), Units.MetersPerSecond.of(0), 0.0);
      shootParams.shotFeasible = false;
      shootParams.shootRotation = new Rotation2d();
      shootParams.shootVelocity = MetersPerSecond.of(0);
      shootParams.launchAngle = Degrees.of(0);
      shootParams.effectiveDistance = Meters.of(0);
    } else {
      shootParams.shotFeasible = true;
      shootParams.shootRotation = compensatedYaw;
      shootParams.shootVelocity = MetersPerSecond.of(v0);
      shootParams.launchAngle = launchAngle;
      shootParams.effectiveDistance = Meters.of(effectiveShotDistance);
    }

    // Sanity: horizontal consistency (optional but helpful)
    final double horiz = Math.hypot(vMuzzleX, vMuzzleY);
    final double expectedHoriz = v0 * cos;
    if (!Double.isFinite(horiz) || Math.abs(horiz - expectedHoriz) > 2.0) {
      // If you want to be strict, return infeasible here. I keep it permissive.
      // return new ShotSolution(false, new Rotation2d(), Units.MetersPerSecond.of(0), 0.0);
    }

    // System.out.println("v_0:" + vField + ", v_c:" + compensatedMuzzle);

    return shootParams;
  }

  private double computeTimeOfFlight(double A4, double A2, double A1, double A0) {
    // Normalize: t^4 + a t^2 + b t + c = 0
    double a = A2 / A4;
    double b = A1 / A4;
    double c = A0 / A4;

    // Special case: nearly biquadratic
    if (Math.abs(b) < 1e-10) {
      // Solve u^2 + a u + c = 0 with u = t^2
      double disc = a * a - 4.0 * c;
      if (disc < 0.0) return Double.NaN;

      double sqrtDisc = Math.sqrt(disc);
      double u1 = (-a + sqrtDisc) / 2.0;
      double u2 = (-a - sqrtDisc) / 2.0;

      double best = Double.POSITIVE_INFINITY;
      if (u1 > 1e-12) {
        double t = Math.sqrt(u1);
        if (t > 1e-6 && t < best) best = t;
      }
      if (u2 > 1e-12) {
        double t = Math.sqrt(u2);
        if (t > 1e-6 && t < best) best = t;
      }
      return Double.isFinite(best) ? best : Double.NaN;
    }

    // Solve resolvent cubic:
    // z^3 + 2a z^2 + (a^2 - 4c) z - b^2 = 0
    double ca = 2.0 * a;
    double cb = a * a - 4.0 * c;
    double cc = -b * b;

    // Depress cubic: z = u - ca/3  => u^3 + P u + Q = 0
    double P = cb - (ca * ca) / 3.0;
    double Q = (2.0 * ca * ca * ca) / 27.0 - (ca * cb) / 3.0 + cc;
    double D = (Q * Q) / 4.0 + (P * P * P) / 27.0;

    double[] zRoots = new double[3];
    int zCount = 0;

    if (D >= 0.0) {
      double sqrtD = Math.sqrt(D);
      double u1 = Math.cbrt(-Q / 2.0 + sqrtD);
      double u2 = Math.cbrt(-Q / 2.0 - sqrtD);
      double u = u1 + u2;
      zRoots[zCount++] = u - ca / 3.0;
    } else {
      double phi = Math.acos((-Q / 2.0) / Math.sqrt(-(P * P * P) / 27.0));
      double m = 2.0 * Math.sqrt(-P / 3.0);

      zRoots[zCount++] = m * Math.cos(phi / 3.0) - ca / 3.0;
      zRoots[zCount++] = m * Math.cos((phi + 2.0 * Math.PI) / 3.0) - ca / 3.0;
      zRoots[zCount++] = m * Math.cos((phi + 4.0 * Math.PI) / 3.0) - ca / 3.0;
    }

    double bestT = Double.POSITIVE_INFINITY;

    for (int i = 0; i < zCount; i++) {
      double z = zRoots[i];
      if (z <= 1e-12) continue; // need positive s^2

      double s = Math.sqrt(z);

      double p = 0.5 * (a + z) - b / (2.0 * s);
      double q = 0.5 * (a + z) + b / (2.0 * s);

      // (t^2 + s t + p)(t^2 - s t + q)=0

      // t^2 + s t + p = 0
      {
        double disc = s * s - 4.0 * p;
        if (disc >= 0.0) {
          double sqrtDisc = Math.sqrt(disc);
          double t1 = (-s + sqrtDisc) / 2.0;
          double t2 = (-s - sqrtDisc) / 2.0;
          if (t1 > 1e-6 && t1 < bestT) bestT = t1;
          if (t2 > 1e-6 && t2 < bestT) bestT = t2;
        }
      }

      // t^2 - s t + q = 0
      {
        double disc = s * s - 4.0 * q;
        if (disc >= 0.0) {
          double sqrtDisc = Math.sqrt(disc);
          double t1 = (s + sqrtDisc) / 2.0;
          double t2 = (s - sqrtDisc) / 2.0;
          if (t1 > 1e-6 && t1 < bestT) bestT = t1;
          if (t2 > 1e-6 && t2 < bestT) bestT = t2;
        }
      }
    }

    return Double.isFinite(bestT) ? bestT : Double.NaN;
  }
}
