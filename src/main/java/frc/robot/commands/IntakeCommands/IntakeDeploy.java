package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class IntakeDeploy extends Command {

  IntakeSubsystem intakeSubsystem;

  public IntakeDeploy(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
  }

  @Override
  public void end(boolean interrupted) {
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
