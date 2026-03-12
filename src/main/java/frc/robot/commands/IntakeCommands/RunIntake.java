package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class RunIntake extends Command {

  IntakeSubsystem intakeSubsystem;

  public RunIntake(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
  }

  @Override
  public void execute() {
    intakeSubsystem.SetIntakeMotorSpeed(Constants.Intake.kIntakeMotorSpeed);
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
