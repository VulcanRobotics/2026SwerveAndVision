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
    System.out.println("GOING DOWN");
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
  }

  @Override
  public void end(boolean interrupted) {
    System.out.println("GOING UP");
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
  }
}
