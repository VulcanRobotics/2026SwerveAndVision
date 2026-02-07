package frc.robot.commands.SpindexerAndKickerCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;

public class FeedTurret extends Command {
  private final KickerSubsystem kicker;
  private final SpindexerSubsystem spindexer;
  private boolean reachedKickerSpeed;

  public FeedTurret(KickerSubsystem kicker, SpindexerSubsystem spindexer) {
    this.kicker = kicker;
    this.spindexer = spindexer;

    addRequirements(kicker, spindexer);
  }

  @Override
  public void initialize() {
    reachedKickerSpeed = false;
  }

  @Override
  public void execute() {
    kicker.SetKickerVelocity(Constants.Kicker.kKickerVelocity);

    if (kicker.AtSpeed() && !reachedKickerSpeed) {
      reachedKickerSpeed = true;
    }

    if (reachedKickerSpeed) {
      spindexer.SetSpindexerVelocity(Constants.Spindexer.kSpindexerVelocity);
    }
  }

  @Override
  public void end(boolean interrupted) {
    kicker.SetKickerVelocity(RPM.of(0));
    spindexer.SetSpindexerVelocity(RPM.of(0));
  }
}
