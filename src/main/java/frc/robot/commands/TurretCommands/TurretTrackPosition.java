package frc.robot.commands.TurretCommands;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.turret.TurretSubsystem;

public class TurretTrackPosition extends Command {
  TurretSubsystem turretSubsystem;
  Drive drive;
  Pose2d targetPose;

  public TurretTrackPosition(TurretSubsystem turret, Drive drive, Pose2d targetPose) {
    turretSubsystem = turret;
    this.drive = drive;

    this.targetPose = targetPose;

    addRequirements(turret);
  }

  @Override
  public void execute() {
    // get vector between robot and pos
    // apply turret offset
    // find target angle based on position
    // subtract robot heading
    // setAngle function

    Pose2d robotPose = drive.getPose();

    Translation2d turretPosition =
        robotPose
            .getTranslation()
            .plus(
                Constants.Turret.turretOffset.rotateAround(
                    robotPose.getTranslation(), robotPose.getRotation()));

    Rotation2d rotationToTarget = RotationToTarget(turretPosition, targetPose.getTranslation());

    double turretAngle =
        (rotationToTarget.getMeasure().minus(robotPose.getRotation().getMeasure()).in(Degrees)
                + 360)
            % 360;

    SmartDashboard.putNumber("Turret Tracking Angle", turretAngle);

    // turretSubsystem.SetTurretAngle(Degrees.of(turretAngle));
  }

  @Override
  public void end(boolean interrupted) {
    turretSubsystem.SetTurretMotorSpeed(0);
  }

  private static Rotation2d RotationToTarget(Translation2d pos, Translation2d target) {
    Translation2d delta = target.minus(pos); // vector turret -> target
    return delta.getAngle();
  }
}
