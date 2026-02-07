package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class ToggleIntake extends Command {

  IntakeSubsystem intakeSubsystem;
  public boolean intakeDown = false;
  public boolean reachedTarget = false;

  public ToggleIntake(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    reachedTarget = false;
  }

  @Override
  public void execute() {
    if (intakeDown == true) {
      reachedTarget = intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
    } else {
      reachedTarget = intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
    }
  }

  @Override
  public boolean isFinished() {
    return reachedTarget;
  }

  @Override
  public void end(boolean interrupted) {
    intakeDown = !intakeDown;
  }
}
