package frc.robot.commands.IntakeCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;

public class ShakeIntake extends Command {
  IntakeSubsystem intakeSubsystem;

  public ShakeIntake(IntakeSubsystem intake) {

    intakeSubsystem = intake;

    addRequirements(intake);
  }

  @Override
  public void initialize() {
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorUpPos);
  }

  @Override
  public void execute() {
    intakeSubsystem.SetIntakeMotorVelocity(RPM.of(Constants.Intake.kIntakeMotorSpeed));
  }

  @Override
  public void end(boolean interrupted) {
    // intakeSubsystem.SetIntakeMotorSpeed(0);
    intakeSubsystem.SetDeployMotorPosition(Constants.Intake.kDeployMotorDownPos);
  }
}
