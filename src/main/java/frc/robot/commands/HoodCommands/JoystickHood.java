package frc.robot.commands.HoodCommands;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hood.HoodIOReal;
import frc.robot.subsystems.hood.HoodSubsystem;

public class JoystickHood extends Command {

  HoodIOReal hoodIOReal;
  HoodSubsystem hoodSubsystem;
  double moveDir, targetAngle;

  public JoystickHood(HoodSubsystem hood, double moveSpeed) {
    hoodSubsystem = hood;
    moveDir = moveSpeed;
    targetAngle = 17.9;
    addRequirements(hood);
  }

  @Override
  public void initialize() {
    targetAngle = hoodSubsystem.GetHoodAngle().in(Degrees);
  }

  @Override
  public void execute() {
    targetAngle += moveDir;
    hoodSubsystem.SetHoodAngle(Degrees.of(targetAngle));
  }

  @Override
  public void end(boolean interrupted) {
    hoodSubsystem.SetHoodSpeed(0);
  }
}
