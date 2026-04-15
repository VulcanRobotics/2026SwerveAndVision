package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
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

  boolean turretAtAngle = false;
  boolean shooterUpToSpeed = false;
  boolean hoodAtAngle = false;

  private final TargetingParameters targetingParams;

  LoggedNetworkNumber latencyCompenstation =
      new LoggedNetworkNumber(
          "/Tuning/Turret/TargetingLatencyCompensation",
          Constants.Turret.targetingLatencyCompensation);

  public TargetPosition(
      TurretSubsystem turret,
      ShooterSubsystem shooter,
      KickerSubsystem kicker,
      HoodSubsystem hood,
      Drive drive,
      TargetingParameters params) {

    turretSubsystem = turret;
    driveSubsystem = drive;
    shooterSubsystem = shooter;
    kickerSubsystem = kicker;
    hoodSubsystem = hood;

    targetingParams = params;

    addRequirements(turret, shooter, kicker, hood);
  }

  @Override
  public void initialize() {
    turretSubsystem.ResetTurretController();

    shooterUpToSpeed = false;
    turretAtAngle = false;
    hoodAtAngle = false;
  }

  @Override
  public void execute() {

    // Field-relative velocity (x,y) of our robot
    ChassisSpeeds chassisSpeeds = driveSubsystem.getChassisSpeeds();
    chassisSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(chassisSpeeds, driveSubsystem.getRotation());

    // Robot-relative additional velocity at the turret due to rotation of the robot
    Translation2d turretTangentialVel =
        new Translation2d(
                -Constants.Turret.turretOffset.getY(), Constants.Turret.turretOffset.getX())
            .times(chassisSpeeds.omegaRadiansPerSecond);

    // Current field-relative rotation of the robot
    Rotation2d robotRotation = driveSubsystem.getPose().getRotation();

    // Projected future field-relative rotation of the robot
    /*Rotation2d futureRobotRotation =
    robotRotation.plus(
        Rotation2d.fromRadians(
            chassisSpeeds.omegaRadiansPerSecond * latencyCompenstation.get()));*/

    // Field-relative velocity at the turret
    Translation2d turretVelocity =
        new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond)
            ;//.plus(turretTangentialVel.rotateBy(robotRotation)); // robot

    Translation2d turretPosition =
        driveSubsystem
            .getPose()
            .getTranslation()
            .plus(Constants.Turret.turretOffset.rotateBy(robotRotation));

    /*double shooterVelocity =
        targetingParams.dataMap.getInterpolated(new InterpolatingDouble(effectiveDistance)).rpm();

    // Compute turretAngle, from absolute angle, now relative to robotRotation
    double turretAngle =
        (shotVelocity.getAngle().getMeasure().minus(robotRotation.getMeasure()).in(Degrees)
                + Constants.Turret.turretRotationOffset
                + 360)
            % 360;

    Logger.recordOutput("Future Pose", new Pose2d(futureRobotPosition, futureRobotRotation));*/

    ShotParams shotParams = GetShotParamsIteratively(turretPosition, turretVelocity);

    Translation2d futurePosition = turretPosition.plus(turretVelocity.times(shotParams.time()));

    Angle shotAngle = targetingParams.targetPosition.minus(futurePosition).getAngle().getMeasure();

    // Compute turretAngle, from absolute angle, now relative to robotRotation

    double turretAngle =
        (shotAngle.minus(robotRotation.getMeasure()).in(Degrees)
                + Constants.Turret.turretRotationOffset
                + 360)
            % 360;

    Angle hoodAngle = Degrees.of(shotParams.hoodAngle());

    if (hoodSubsystem.SetHoodAngle(hoodAngle)) {
      hoodAtAngle = true;
    }

    if (shooterSubsystem.SetShooterVelocity(RPM.of(shotParams.rpm()))) {
      shooterUpToSpeed = true;
    }

    if (turretSubsystem.SetTurretAngle(Degrees.of(turretAngle))) {
      turretAtAngle = true;
    }

    if (turretAtAngle && hoodAtAngle && (shooterUpToSpeed || targetingParams.bypassKickerDelay)) {
      kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity);
    }

    /*Logger.recordOutput("distance", distance);
    Logger.recordOutput("Dynamic Effective distance", effectiveDistance);
    Logger.recordOutput("Required Vel", requiredSpeed);

    Logger.recordOutput("Robot vel X", turretVelocity.getX());
    Logger.recordOutput("Robot vel Y", turretVelocity.getY());*/
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.StopVelocityCommand();
    kickerSubsystem.StopVelocityCommand();
    turretSubsystem.SetTurretMotorSpeed(0);

    hoodSubsystem.SetHoodAngle(Constants.Hood.minAngle);
  }

  private ShotParams GetShotParamsIteratively(
      Translation2d currentPosition, Translation2d velocity) {

    double initialDistance = targetingParams.targetPosition.minus(currentPosition).getNorm();

    double tof =
        Constants.shootingMap.getInterpolated(new InterpolatingDouble(initialDistance)).time();
    double lastTof = 0;

    double effectiveDistance = initialDistance;

    for (int i = 0; i < Constants.maxShotInterations; ) {

      Translation2d futurePosition = currentPosition.plus(velocity.times(tof));

      effectiveDistance = targetingParams.targetPosition.getDistance(futurePosition);

      lastTof = tof;
      tof =
          Constants.shootingMap.getInterpolated(new InterpolatingDouble(effectiveDistance)).time();

      if (Math.abs(tof - lastTof) < Constants.tofTolerance) {
        Logger.recordOutput("Shooting Iteration Count", i);

        break;
      }
    }

    Logger.recordOutput("Dynamic Effective distance", effectiveDistance);

    return Constants.shootingMap.getInterpolated(new InterpolatingDouble(effectiveDistance));
  }
}
