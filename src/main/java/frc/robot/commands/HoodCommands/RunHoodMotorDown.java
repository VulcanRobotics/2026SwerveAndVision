package frc.robot.commands.HoodCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hood.HoodIO;
import frc.robot.subsystems.hood.HoodSubsystem;

public class RunHoodMotorDown extends Command {

  HoodSubsystem hoodSubsystem;

  public RunHoodMotorDown(HoodSubsystem hood) {

    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
    hoodSubsystem.SetHoodSpeed(-HoodIO.targetSpeed.getAsDouble());
  }

  @Override
  public void end(boolean interrupted) {
    hoodSubsystem.SetHoodSpeed(0);
  }
}
