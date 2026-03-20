package frc.robot.commands.HoodCommands;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hood.HoodSubsystem;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class SetHoodAngle extends Command {

  HoodSubsystem hoodSubsystem;

  LoggedNetworkNumber targetAngle = new LoggedNetworkNumber("/Tuning/Hood/SetHoodToAngle", 0);

  boolean reachedTarget = false;

  public SetHoodAngle(HoodSubsystem hood) {
    hoodSubsystem = hood;

    addRequirements(hood);
  }

  @Override
  public void initialize() {
    reachedTarget = false;
  }

  @Override
  public void execute() {
    // reachedTarget = hoodSubsystem.SetHoodAngle(Degrees.of(targetAngle.getAsDouble()));
    hoodSubsystem.SetHoodAngle(Degrees.of(targetAngle.getAsDouble()));

    System.out.println("running Command");
  }

  @Override
  public boolean isFinished() {
    return reachedTarget;
  }

  @Override
  public void end(boolean interrupted) {
    hoodSubsystem.SetHoodSpeed(0);
  }
}
