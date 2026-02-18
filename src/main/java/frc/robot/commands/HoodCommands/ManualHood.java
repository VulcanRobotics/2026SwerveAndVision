package frc.robot.commands.HoodCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.hood.HoodSubsystem;
import java.util.function.DoubleSupplier;

public class ManualHood {

  public static Command joystickHoodControl(
      HoodSubsystem hoodSubsystem, DoubleSupplier axisSupply) {
    return Commands.run(
        () -> {
          double speed =
              axisSupply.getAsDouble();//MathUtil.applyDeadband(MathUtil.clamp(axisSupply.getAsDouble(), -1.0, 1.0), 0.1);

          hoodSubsystem.SetHoodSpeed(speed);
        },
        hoodSubsystem);
  }
}
