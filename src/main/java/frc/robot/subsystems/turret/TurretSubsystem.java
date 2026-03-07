package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class TurretSubsystem extends SubsystemBase {

  TurretIO io;

  TurretIOInputsAutoLogged turretInputs = new TurretIOInputsAutoLogged();

  LoggedNetworkNumber turretAngleLogger = new LoggedNetworkNumber("Current Turret Angle", 0);

  public TurretSubsystem(TurretIO newIo) {
    io = newIo;
  }

  public boolean SetTurretAngle(Angle angle) {
    return io.SetTurretAngle(angle);
  }

  public Angle GetTurretAngle() {
    return io.GetTurretAngle();
  }

  public void ResetTurretController() {
    io.ResetTurretController();
  }

  public void SetTurretMotorSpeed(double speed) {
    io.SetTurretMotorSpeed(speed);
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    turretAngleLogger.set(turretInputs.currentTurretAngle.in(Degrees));

    io.updateInputs(turretInputs);

    Logger.processInputs("Turret", turretInputs);
  }
}
