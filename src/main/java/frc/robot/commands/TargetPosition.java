package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.math.filter.LinearFilter;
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
import org.littletonrobotics.junction.Logger;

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

  private LinearFilter averageIterationCount = LinearFilter.movingAverage(50);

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

    double rotVelocity = chassisSpeeds.omegaRadiansPerSecond;

    // Robot-relative additional velocity at the turret due to rotation of the robot
    Translation2d turretTangentialVel =
        new Translation2d(
                -Constants.Turret.turretOffset.getY(), Constants.Turret.turretOffset.getX())
            .times(rotVelocity);
    
    Pose2d robotPose = driveSubsystem.getPose();

    // Field-relative velocity at the turret
    Translation2d turretVelocity =
        new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond)
            .plus(turretTangentialVel.rotateBy(robotPose.getRotation())); // robot

    TargetingSolution solution = GetShotParamsIteratively(robotPose, turretVelocity, rotVelocity);

    Angle shotAngle = targetingParams.targetPosition.minus(solution.virtualTurretPosition).getAngle().getMeasure();

    // Compute turretAngle, from absolute angle, now relative to robotRotation

    double turretAngle =
        (shotAngle.minus(robotPose.getRotation().getMeasure()).in(Degrees)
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
      kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity);
    }
  }

  @Override
  public void end(boolean interrupted) {
    shooterSubsystem.StopVelocityCommand();
    kickerSubsystem.StopVelocityCommand();
    turretSubsystem.SetTurretMotorSpeed(0);

    hoodSubsystem.SetHoodAngle(Constants.Hood.minAngle);
  }

  private TargetingSolution GetShotParamsIteratively(
      Pose2d robotPose, Translation2d velocity, double angularVel) {

    Translation2d turretPosition = GetTurretPosition(robotPose);

    double initialDistance = targetingParams.targetPosition.minus(turretPosition).getNorm();

    double tof =
        Constants.shootingMap.getInterpolated(new InterpolatingDouble(initialDistance)).time();
    double lastTof = 9999; // something large so that intial check always fails

    double effectiveDistance = initialDistance;

    Translation2d futureTurretPosition = turretPosition;

    int numOfIterations = 0;

    for (int i = 0; i < Constants.maxShotInterations; i++) {

      if (Math.abs(tof - lastTof) < Constants.tofTolerance) {
        break;
      }

      numOfIterations++;

      Rotation2d futureRobotRotation =
      robotPose.getRotation().plus(
        Rotation2d.fromRadians(
            angularVel * tof));

      Translation2d futureRobotPosition = robotPose.getTranslation().plus(velocity.times(tof));

      futureTurretPosition = GetTurretPosition(new Pose2d(futureRobotPosition, futureRobotRotation));

      effectiveDistance = targetingParams.targetPosition.getDistance(futureTurretPosition);

      lastTof = tof;

      tof =
          Constants.shootingMap.getInterpolated(new InterpolatingDouble(effectiveDistance)).time();
    }

    Logger.recordOutput("Average Shot Iteration Count", averageIterationCount.calculate(numOfIterations));

    Logger.recordOutput("Dynamic Effective distance", effectiveDistance);

    ShotParams shotParams = Constants.shootingMap.getInterpolated(new InterpolatingDouble(effectiveDistance));

    return new TargetingSolution(shotParams, futureTurretPosition);
  }

  private Translation2d GetTurretPosition(Pose2d robotPose) {
    return robotPose
            .getTranslation()
            .plus(Constants.Turret.turretOffset.rotateBy(robotPose.getRotation()));
  }

  public record TargetingSolution(ShotParams shotParams, Translation2d virtualTurretPosition) {}
}
