package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class RunHoodMotorDown extends Command {

  HoodSubsystem hoodSubsystem;

  public static LoggedNetworkNumber TargetDownSpeed =
      new LoggedNetworkNumber("/Tuning/Hood/TargetHoodDownSpeed", -1);

  // public static double hoodTargetPos = TargetDownSpeed.getAsDouble();

  public RunHoodMotorDown(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    hoodSubsystem.SetHoodSpeed(-0.5);
  }

  @Override
  public void end(boolean interrupted) {}
}
