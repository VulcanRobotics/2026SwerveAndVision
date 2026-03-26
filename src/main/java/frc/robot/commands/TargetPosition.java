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
          "/Tuning/Turret/Targeting Latency Compensation",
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

    Translation2d robotVelocity =
        new Translation2d(
            chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond); // robot relative

    Translation2d futurePos =
        driveSubsystem
            .getPose()
            .getTranslation()
            .plus(robotVelocity.times(latencyCompenstation.getAsDouble()));
    Rotation2d robotRotation =
        driveSubsystem.getPose().getRotation(); // maybe add rotational prediction too

    // add compenstation for turret velocity when rotating

    Translation2d turretPosition =
        futurePos.plus(Constants.Turret.turretOffset.rotateBy(robotRotation));

    Translation2d toTarget = targetingParams.targetPosition.minus(turretPosition);
    double distance = toTarget.getNorm();
    Translation2d targetDirection = toTarget.div(distance);

    ShotParams params = Constants.shooterMapOne.getInterpolated(new InterpolatingDouble(distance));
    double horizontalSpeed = distance / params.time();

    Translation2d targetVelocity = targetDirection.times(horizontalSpeed);

    Translation2d shotVelocity = targetVelocity.minus(robotVelocity);

    double requiredSpeed = shotVelocity.getNorm();

    double effectiveDistance = VelocityToEffectiveDistance(requiredSpeed);

    boolean inZoneOne = true; // distance <= Constants.shooterMapOne.lastKey().value;

    double shooterVelocity = // GetShooterVelocity(distance, inZoneOne);
        Constants.shooterMapOne.getInterpolated(new InterpolatingDouble(effectiveDistance)).rpm();

    double turretAngle =
        (shotVelocity.getAngle().getMeasure().minus(robotRotation.getMeasure()).in(Degrees)
                + Constants.Turret.turretRotationOffset
                + 360)
            % 360;

    Angle hoodAngle;

    Logger.recordOutput(
        "Future Pos and Shot Direction", new Pose2d(futurePos, shotVelocity.getAngle()));

    if (targetingParams.isPassing) {
      hoodAngle = Constants.Hood.passingAngle;
    } else {
      hoodAngle = inZoneOne ? Constants.Hood.zoneOneHoodAngle : Constants.Hood.zoneTwoHoodAngle;
    }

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
    /*SmartDashboard.putNumber("Effective distance", effectiveDistance);
    SmartDashboard.putNumber("Required Vel", requiredSpeed);*/

    /* SmartDashboard.putNumber("Robot vel X", robotVelocity.getX());
    SmartDashboard.putNumber("Robot vel Y", robotVelocity.getY());*/
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.SetShooterVelocity(RPM.of(0));
    kickerSubsystem.SetKickerVelocity(RPM.of(0));
    turretSubsystem.SetTurretMotorSpeed(0);

    hoodSubsystem.SetHoodAngle(Constants.Hood.minAngle);
  }

  private double GetShooterVelocity(
      double distance,
      boolean inZoneOne) { // uses first map until distance is larger than its last data point
    if (targetingParams.isPassing) {
      return Constants.Shooter.shooterPassingVelocity.in(RPM);
    } else {
      if (inZoneOne) {
        return Constants.shooterMapOne.getInterpolated(new InterpolatingDouble(distance)).rpm();
      } else {
        return Constants.shooterMapTwo.getInterpolated(new InterpolatingDouble(distance)).rpm();
      }
    }
  }

  public double VelocityToEffectiveDistance(double velocity) {
    double lowerVel = -1;
    double lowerDist = -1;

    for (Map.Entry<InterpolatingDouble, ShotParams> entry : Constants.shooterMapOne.entrySet()) {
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

    return Constants.shooterMapOne.lastKey().value; // returns max value if out of range
  }
}
