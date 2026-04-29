package frc.robot.commands.SpindexerAndKickerCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;

public class FeedTurretAfterKicker extends Command {
  private final SpindexerSubsystem spindexer;
  private final KickerSubsystem kicker;

  private boolean kickerAtSpeed = false;

  public FeedTurretAfterKicker(SpindexerSubsystem spindexer, KickerSubsystem kicker) {
    this.spindexer = spindexer;
    this.kicker = kicker;

    addRequirements(spindexer);
  }

  @Override
  public void initialize() {
    kickerAtSpeed = false;
  }

  @Override
  public void execute() {
    if (kicker.AtSpeed()) {
      kickerAtSpeed = true;
    }

    if (kickerAtSpeed) {
      spindexer.SetSpindexerVelocity(Constants.Spindexer.kSpindexerVelocity);
    }
  }

  @Override
  public void end(boolean interrupted) {
    spindexer.SetSpindexerVelocity(RPM.of(0));
  }
}
