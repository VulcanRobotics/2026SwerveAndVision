package frc.robot.commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class IntakeRetract extends Command {

  IntakeSubsystem intakeSubsystem;
  public boolean reachedTarget = false;

  public IntakeRetract(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    reachedTarget = false;
  }

  @Override
  public void execute() {
    if (reachedTarget = false) {
      System.out.println("GOING UP");
      reachedTarget = intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
    }
  }

  @Override
  public boolean isFinished() {
    return reachedTarget;
  }

  @Override
  public void end(boolean interrupted) {}
}
