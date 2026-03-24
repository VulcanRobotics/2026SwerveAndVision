package frc.robot.commands.SpindexerAndKickerCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;

public class BackDrive extends Command {

  SpindexerSubsystem spindexerSubsystem;
  KickerSubsystem kickerSubsystem;

  public BackDrive(SpindexerSubsystem spindexer, KickerSubsystem kicker) {
    spindexerSubsystem = spindexer;
    kickerSubsystem = kicker;

    addRequirements(kicker, spindexer);
  }

  @Override
  public void execute() {
    kickerSubsystem.SetKickerVelocity(Constants.Kicker.kKickerVelocity.times(-1));
    spindexerSubsystem.SetSpindexerVelocity(Constants.Spindexer.kSpindexerVelocity.times(-1));
  }

  @Override
  public void end(boolean interrupted) {
    kickerSubsystem.SetKickerVelocity(RPM.of(0));
    spindexerSubsystem.SetSpindexerVelocity(RPM.of(0));
  }
}
