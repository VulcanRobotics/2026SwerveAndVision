package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import edu.wpi.first.math.MathUtil;
public class ManualHood extends Command {

  HoodSubsystem hoodSubsystem;

  public static LoggedNetworkNumber TargetPos =
      new LoggedNetworkNumber("/Tuning/Hood/TargetPosition");

  public ManualHood(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
    hoodSubsystem.SetHoodPosition(MathUtil.clamp(TargetPos.getAsDouble(), Constants.Hood.kMinHoodPos, Constants.Hood.kMaxHoodPos));
  }

  @Override
  public void end(boolean interrupted) {}
}
