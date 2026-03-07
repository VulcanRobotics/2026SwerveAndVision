package frc.robot.commands.TurretCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.TurretSubsystem;
import java.util.function.DoubleSupplier;

public class ManualTurretJoystick extends Command {

  TurretSubsystem turretSubsystem;
  DoubleSupplier inputAxis;

  public ManualTurretJoystick(TurretSubsystem turret, DoubleSupplier axis) {
    turretSubsystem = turret;
    inputAxis = axis;

    addRequirements(turret);
  }

  @Override
  public void execute() {
    turretSubsystem.SetTurretMotorSpeed(MathUtil.applyDeadband(-inputAxis.getAsDouble(), 0.1));
  }
}
