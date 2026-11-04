package frc.robot.commands.TurretCommands;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.turret.TurretSubsystem;
import java.util.function.DoubleSupplier;

public class ManualTurretJoystick extends Command {

  TurretSubsystem turretSubsystem;
  DoubleSupplier inputAxis;

  boolean reachedTarget = false;

  public ManualTurretJoystick(TurretSubsystem turret, DoubleSupplier axis) {
    turretSubsystem = turret;
    inputAxis = axis;

    addRequirements(turret);
  }

  @Override
  public void initialize() {
    reachedTarget = false;
    turretSubsystem.ResetTurretController();
  }

  @Override
  public void execute() {

    double joystickPercent = MathUtil.applyDeadband(-inputAxis.getAsDouble(), 0.1);
    double targetDegrees = 90.0 + (joystickPercent * 60.0);

    reachedTarget = turretSubsystem.SetTurretAngle(Degrees.of(targetDegrees));

    // reachedTarget =
    // turretSubsystem.SetTurretAngle((MathUtil.applyDeadband(-inputAxis.getAsDouble(), 0.1)));
  }

  @Override
  public boolean isFinished() {
    return reachedTarget;
  }

  @Override
  public void end(boolean interrupted) {
    turretSubsystem.SetTurretMotorSpeed(0);
  }
}
