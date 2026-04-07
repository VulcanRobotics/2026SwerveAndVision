package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.geometry.Pose2d;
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
import java.util.Map;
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
    ChassisSpeeds chassisSpeeds = driveSubsystem.getChassisSpeeds();
    chassisSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(chassisSpeeds, driveSubsystem.getRotation());

    Translation2d turretTangentialVel =
        new Translation2d(
                -Constants.Turret.turretOffset.getY(), Constants.Turret.turretOffset.getX())
            .times(chassisSpeeds.omegaRadiansPerSecond);

    Rotation2d robotRotation = driveSubsystem.getPose().getRotation();

    Rotation2d futureRotation =
        robotRotation.plus(
            Rotation2d.fromRadians(
                chassisSpeeds.omegaRadiansPerSecond * latencyCompenstation.get()));

    Translation2d turretVelocity =
        new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond)
            .plus(turretTangentialVel.rotateBy(robotRotation)); // robot
    // relative

    Translation2d futurePos =
        driveSubsystem
            .getPose()
            .getTranslation()
            .plus(turretVelocity.times(latencyCompenstation.getAsDouble()));

    // add compenstation for turret velocity when rotating

    Translation2d turretPosition =
        futurePos.plus(Constants.Turret.turretOffset.rotateBy(futureRotation));

    Translation2d toTarget = targetingParams.targetPosition.minus(turretPosition);
    double distance = toTarget.getNorm();
    Translation2d targetDirection = toTarget.div(distance);

    ShotParams params = targetingParams.dataMap.getInterpolated(new InterpolatingDouble(distance));
    double horizontalSpeed = distance / params.time();

    Translation2d targetVelocity = targetDirection.times(horizontalSpeed);

    Translation2d shotVelocity = targetVelocity.minus(turretVelocity);

    double requiredSpeed = shotVelocity.getNorm();

    double effectiveDistance = VelocityToEffectiveDistance(requiredSpeed);

    // double distanceToUse = Constants.shootOnTheMove ? effectiveDistance : distance;

    double shooterVelocity =
        targetingParams.dataMap.getInterpolated(new InterpolatingDouble(effectiveDistance)).rpm();

    double turretAngle =
        (shotVelocity.getAngle().getMeasure().minus(robotRotation.getMeasure()).in(Degrees)
                + Constants.Turret.turretRotationOffset
                + 360)
            % 360;

    Logger.recordOutput("Future Pose", new Pose2d(futurePos, futureRotation));

    Angle hoodAngle =
        Degrees.of(
            targetingParams
                .dataMap
                .getInterpolated(new InterpolatingDouble(effectiveDistance))
                .hoodAngle());

    if (hoodSubsystem.SetHoodAngle(hoodAngle)) {
      hoodAtAngle = true;
    }

    if (shooterSubsystem.SetShooterVelocity(RPM.of(shooterVelocity))) {
      shooterUpToSpeed = true;
    }

    if (turretSubsystem.SetTurretAngle(Degrees.of(turretAngle))) {
      turretAtAngle = true;
    }

    if (turretAtAngle && hoodAtAngle && (shooterUpToSpeed || targetingParams.bypassKickerDelay)) {
      kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity);
    }

    Logger.recordOutput("distance", distance);
    Logger.recordOutput("Dynamic Effective distance", effectiveDistance);
    Logger.recordOutput("Required Vel", requiredSpeed);

    Logger.recordOutput("Robot vel X", turretVelocity.getX());
    Logger.recordOutput("Robot vel Y", turretVelocity.getY());
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.StopVelocityCommand();
    kickerSubsystem.StopVelocityCommand();
    turretSubsystem.SetTurretMotorSpeed(0);

    hoodSubsystem.SetHoodAngle(Constants.Hood.minAngle);
  }

  public double VelocityToEffectiveDistance(double velocity) {
    double lowerVel = -1;
    double lowerDist = -1;

    for (Map.Entry<InterpolatingDouble, ShotParams> entry : targetingParams.dataMap.entrySet()) {
      double distance = entry.getKey().value;
      double vel = distance / entry.getValue().time();

      if (vel >= velocity) {
        if (lowerVel == -1) {
          return distance;
        }

        double t = (velocity - lowerVel) / (vel - lowerVel);

        return (distance - lowerDist) * t + lowerDist;
      }

      lowerDist = distance;
      lowerVel = vel;
    }

    return targetingParams.dataMap.lastKey().value; // returns max value if out of range
  }
}
