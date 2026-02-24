package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class RunHoodMotorDown extends Command {

  HoodSubsystem hoodSubsystem;

  public static LoggedNetworkNumber TargetDownSpeed =
      new LoggedNetworkNumber("/Tuning/Hood/TargetHoodDownSpeed", Constants.Hood.hoodSpeed);

  public RunHoodMotorDown(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    hoodSubsystem.SetHoodSpeed(-TargetDownSpeed.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    hoodSubsystem.SetHoodSpeed(0);
  }
}
