package frc.robot.commands.SpindexerAndKickerCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.kicker.KickerSubsystem;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class FeedTurret extends Command {
  private final KickerSubsystem kicker;
  private final SpindexerSubsystem spindexer;
  private boolean reachedKickerSpeed;

  LoggedNetworkNumber kickerVelocity =
      new LoggedNetworkNumber(
          "/Tuning/Kicker/KickerMotor/TargetVelocity", Constants.Kicker.kKickerVelocity.in(RPM));
  LoggedNetworkNumber spindexerVelocity =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/TargetVelocity",
          Constants.Spindexer.kSpindexerVelocity.in(RPM));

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
    kicker.SetKickerVelocity(RPM.of(kickerVelocity.get()));

    if (kicker.AtSpeed() && !reachedKickerSpeed) {
      reachedKickerSpeed = true;
    }

    if (reachedKickerSpeed) {
      spindexer.SetSpindexerVelocity(RPM.of(spindexerVelocity.get()));
    }
  }

  @Override
  public void end(boolean interrupted) {
    kicker.SetKickerVelocity(RPM.of(0));
    spindexer.SetSpindexerVelocity(RPM.of(0));
  }
}
