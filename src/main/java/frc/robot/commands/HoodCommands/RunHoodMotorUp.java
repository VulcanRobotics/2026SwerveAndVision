package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class RunHoodMotorUp extends Command {

  HoodSubsystem hoodSubsystem;

  public static LoggedNetworkNumber TargetUpSpeed =
      new LoggedNetworkNumber("/Tuning/Hood/TargetHoodUpSpeed", Constants.Hood.hoodSpeed);

  public RunHoodMotorUp(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    hoodSubsystem.SetHoodSpeed(-TargetUpSpeed.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    hoodSubsystem.SetHoodSpeed(0);
  }
}
