package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class RunIntake extends Command {

  IntakeSubsystem intakeSubsystem;

  public LoggedNetworkNumber TargetDeployMotorDownrunPos =
      new LoggedNetworkNumber(
          "/Tuning/Intake/DeployMotor/TargetPosDownRun", Constants.Intake.kDeployMotorDownPos);
  public LoggedNetworkNumber IntakeSpeed =
      new LoggedNetworkNumber(
          "/Tuning/Intake/DeployMotor/TargetIntakeSpeed", Constants.Intake.kIntakeMotorSpeed);

  public RunIntake(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    intakeSubsystem.SetDeployMotorPosition(TargetDeployMotorDownrunPos.getAsDouble());
  }

  @Override
  public void execute() {
    intakeSubsystem.SetIntakeMotorSpeed(IntakeSpeed.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    intakeSubsystem.SetIntakeMotorSpeed(0);
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
