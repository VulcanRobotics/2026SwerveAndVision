package frc.robot.commands.SpindexerAndKickerCommands;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.spindexer.SpindexerSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class FeedTurret extends Command {
  private final SpindexerSubsystem spindexer;

  LoggedNetworkNumber spindexerVelocity =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/TargetVelocity",
          Constants.Spindexer.kSpindexerVelocity.in(RPM));

  public FeedTurret(SpindexerSubsystem spindexer) {

    this.spindexer = spindexer;

    addRequirements(spindexer);
  }

  @Override
  public void execute() {
    spindexer.SetSpindexerVelocity(RPM.of(spindexerVelocity.get()));
  }

  @Override
  public void end(boolean interrupted) {
    spindexer.SetSpindexerVelocity(RPM.of(0));
  }
}
