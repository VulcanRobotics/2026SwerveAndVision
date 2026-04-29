package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.Constants.ShotParams;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.hood.HoodSubsystem;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.turret.TurretSubsystem;
import frc.robot.util.TargetingParameters;
import frc.robot.util.interpolatingMap.InterpolatingDouble;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class TargetPosition extends Command {

  private final TurretSubsystem turretSubsystem;
  private final ShooterSubsystem shooterSubsystem;
  private final KickerSubsystem kickerSubsystem;
  private final HoodSubsystem hoodSubsystem;
  private final Drive driveSubsystem;

  private final CommandXboxController operatorController;

  boolean turretAtAngle = false;
  boolean shooterUpToSpeed = false;
  boolean hoodAtAngle = false;
  boolean kickerUpToSpeed = false;

  private final TargetingParameters targetingParams;

  private LinearFilter averageIterationCount = LinearFilter.movingAverage(50);

  LoggedNetworkNumber latencyCompensation =
      new LoggedNetworkNumber(
          "/Tuning/targetingLatencyCompensation", Constants.Turret.targetingLatencyCompensation);

  public TargetPosition(
      TurretSubsystem turret,
      ShooterSubsystem shooter,
      KickerSubsystem kicker,
      HoodSubsystem hood,
      Drive drive,
      CommandXboxController operatorController,
      TargetingParameters params) {

    turretSubsystem = turret;
    driveSubsystem = drive;
    shooterSubsystem = shooter;
    kickerSubsystem = kicker;
    hoodSubsystem = hood;

    this.operatorController = operatorController;

    targetingParams = params;

    addRequirements(turret, shooter, kicker, hood);
  }

  @Override
  public void initialize() {
    turretSubsystem.ResetTurretController();

    shooterUpToSpeed = false;
    turretAtAngle = false;
    hoodAtAngle = false;
    kickerUpToSpeed = false;
  }

  @Override
  public void execute() {

    // Field-relative velocity (x,y) of our robot
    ChassisSpeeds chassisSpeeds = driveSubsystem.getChassisSpeeds();
    chassisSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(chassisSpeeds, driveSubsystem.getRotation());

    double angularVelocity = chassisSpeeds.omegaRadiansPerSecond;

    Pose2d robotPose = driveSubsystem.getPose();

    Translation2d chasisVelocity =
        new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond);

    Pose2d compensatedRobotPose =
        GetFutureRobotPose(
            robotPose, chasisVelocity, angularVelocity, latencyCompensation.getAsDouble());

    TargetingSolution solution =
        GetShotParamsIteratively(compensatedRobotPose, chasisVelocity, angularVelocity);

    Translation2d totalRequiredVel =
        targetingParams
            .targetPosition
            .minus(solution.futureTurretPosition)
            .div(solution.shotParams.time());

    // Robot-relative additional velocity at the turret due to rotation of the robot
    Translation2d turretTangentialVel =
        new Translation2d(
                -Constants.Turret.turretOffset.getY(), Constants.Turret.turretOffset.getX())
            .times(angularVelocity);

    // Field-relative velocity at the turret
    Translation2d velocityAtTurret =
        chasisVelocity.plus(turretTangentialVel.rotateBy(robotPose.getRotation().times(-1.0)));

    Translation2d shotVel = totalRequiredVel.minus(velocityAtTurret);

    Angle shotAngle =
        targetingParams
            .targetPosition
            .minus(solution.futureTurretPosition)
            .getAngle()
            .getMeasure(); // shotVel.getAngle().getMeasure();

    // Compute turretAngle, from absolute angle, now relative to robotRotation

    double turretAngle =
        (shotAngle
                    .minus(compensatedRobotPose.getRotation().getMeasure())
                    .in(Degrees) // changed to use compensated rotation - maybe revert?
                + Constants.Turret.turretRotationOffset
                + 360)
            % 360;

    Angle hoodAngle = Degrees.of(solution.shotParams.hoodAngle());

    if (hoodSubsystem.SetHoodAngle(hoodAngle)) {
      hoodAtAngle = true;
    }

    if (shooterSubsystem.SetShooterVelocity(RPM.of(solution.shotParams.rpm()))) {
      shooterUpToSpeed = true;
    }

    if (turretSubsystem.SetTurretAngle(Degrees.of(turretAngle))) {
      turretAtAngle = true;
    }

    if (turretAtAngle && hoodAtAngle && (shooterUpToSpeed || targetingParams.bypassKickerDelay)) {
      if (kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity)) {
        kickerUpToSpeed = true;
      }
    }

    if (kickerUpToSpeed) {
      operatorController.setRumble(RumbleType.kBothRumble, 0.3);
    }

    Logger.recordOutput(
        "/ShootingInfo/TurretPose",
        new Pose2d(GetTurretPosition(robotPose), robotPose.getRotation()));
    Logger.recordOutput(
        "/ShootingInfo/TotalRequiredVelocity", new Pose2d(totalRequiredVel, new Rotation2d()));
    Logger.recordOutput(
        "/ShootingInfo/VelocityAtTurret", new Pose2d(velocityAtTurret, new Rotation2d()));
    Logger.recordOutput("/ShootingInfo/ShotVelocity", new Pose2d(shotVel, new Rotation2d()));

    Logger.recordOutput(
        "/ShootingInfo/ShotProjection",
        new Pose2d(
            robotPose.getTranslation().plus(totalRequiredVel.times(solution.shotParams.time())),
            new Rotation2d()));
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.StopVelocityCommand();
    kickerSubsystem.StopVelocityCommand();
    turretSubsystem.SetTurretMotorSpeed(0);

    operatorController.setRumble(RumbleType.kBothRumble, 0);

    hoodSubsystem.SetHoodAngle(Constants.Hood.minAngle);
  }

  private TargetingSolution
      GetShotParamsIteratively( // consider using targetingParams.dataMap instead of only the
          // shootingMap
          Pose2d robotPose, Translation2d chasisVelocity, double angularVel) {

    Translation2d turretPosition = GetTurretPosition(robotPose);

    double initialDistance = targetingParams.targetPosition.minus(turretPosition).getNorm();

    double tof =
        targetingParams.dataMap.getInterpolated(new InterpolatingDouble(initialDistance)).time();
    double lastTof = 9999; // something large so that intial check always fails

    double effectiveDistance = initialDistance;

    Translation2d futureTurretPosition = turretPosition;

    int numOfIterations = 0;

    for (int i = 0; i < Constants.maxShotInterations; i++) {

      if (Math.abs(tof - lastTof) < Constants.tofTolerance) {
        break;
      }

      numOfIterations++;

      Pose2d futureRobotPose = GetFutureRobotPose(robotPose, chasisVelocity, angularVel, tof);

      futureTurretPosition = GetTurretPosition(futureRobotPose);

      effectiveDistance = targetingParams.targetPosition.getDistance(futureTurretPosition);

      lastTof = tof;

      tof =
          targetingParams
              .dataMap
              .getInterpolated(new InterpolatingDouble(effectiveDistance))
              .time();
    }

    Logger.recordOutput(
        "Average Shot Iteration Count", averageIterationCount.calculate(numOfIterations));

    Logger.recordOutput("Dynamic Effective distance", effectiveDistance);

    ShotParams shotParams =
        targetingParams.dataMap.getInterpolated(new InterpolatingDouble(effectiveDistance));

    return new TargetingSolution(shotParams, futureTurretPosition);
  }

  private Translation2d GetTurretPosition(Pose2d robotPose) {
    return robotPose
        .getTranslation()
        .plus(Constants.Turret.turretOffset.rotateBy(robotPose.getRotation()));
  }

  private Pose2d GetFutureRobotPose(
      Pose2d currentPose, Translation2d velocity, double angularVel, double time) {
    Rotation2d futureRobotRotation =
        currentPose.getRotation().plus(Rotation2d.fromRadians(angularVel * time));

    Translation2d futureRobotPosition = currentPose.getTranslation().plus(velocity.times(time));

    return new Pose2d(futureRobotPosition, futureRobotRotation);
  }

  public record TargetingSolution(ShotParams shotParams, Translation2d futureTurretPosition) {}
}
