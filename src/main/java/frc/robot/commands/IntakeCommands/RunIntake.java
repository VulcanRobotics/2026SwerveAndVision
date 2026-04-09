package frc.robot.commands.IntakeCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.intake.IntakeSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class RunIntake extends Command {

  IntakeSubsystem intakeSubsystem;
  public LoggedNetworkNumber IntakeTargetVelocity =
      new LoggedNetworkNumber("/Tuning/SetIntakeVelocity", 4000);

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
    intakeSubsystem.SetIntakeMotorVelocity(RPM.of(IntakeTargetVelocity.get()));
  }

  @Override
  public void end(boolean interrupted) {
    intakeSubsystem.SetIntakeMotorVelocity(RPM.of(0));
  }
}
