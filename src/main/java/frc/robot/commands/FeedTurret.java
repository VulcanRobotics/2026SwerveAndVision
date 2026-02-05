package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.kicker.Kicker;
import frc.robot.subsystems.spindexer.Spindexer;

public class FeedTurret extends Command {
  private final Kicker kicker;
  private final Spindexer spindexer;

  public FeedTurret(Kicker kicker, Spindexer spindexer) {
    this.kicker = kicker;
    this.spindexer = spindexer;

    addRequirements(kicker, spindexer);
  }

  @Override
  public void execute() {
    kicker.spinUp();

    if (kicker.atSpeed()) {
      spindexer.spin();
    } else {
      spindexer.stop();
    }
  }

  @Override
  public void end(boolean interrupted) {
    kicker.stop();
    spindexer.stop();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
