package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class IntakeDeploy extends Command {

  IntakeSubsystem intakeSubsystem;

  public LoggedNetworkNumber TargetDeployMotorDownPos =
      new LoggedNetworkNumber(
          "/Tuning/Intake/DeployMotor/TargetPosDown", Constants.Intake.kDeployMotorDownPos);

  public IntakeDeploy(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    System.out.println("GOING DOWN");
    intakeSubsystem.SetDeployMotorPosition(TargetDeployMotorDownPos.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    System.out.println("GOING UP");
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
