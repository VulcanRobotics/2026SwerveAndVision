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
    System.out.println("COMMAND STARTED");
    reachedTarget = false;
  }

  @Override
  public void execute() {
    if (intakeDown == true) {
      intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
    } else {
      intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
    }
  }

  @Override
  public void end(boolean interrupted) {
    intakeDown = !intakeDown;
  }
}
