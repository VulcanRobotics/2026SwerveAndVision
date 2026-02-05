package frc.robot.subsystems.turret;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Constants;

public class TurretIOReal implements TurretIO {
  private TalonFX turretMotor = new TalonFX(13);

  private TalonFXConfiguration turretMotorConfig = new TalonFXConfiguration();

  private CANcoder directEncoder = new CANcoder(6, "RoboRio");

  private double turretAngle;

  public TurretIOReal() {
    var slot0Configs = turretMotorConfig.Slot0;
    slot0Configs.kS = 0;
    slot0Configs.kV = 0;
    slot0Configs.kA = 0;
    slot0Configs.kP = 0;
    slot0Configs.kI = 0;
    slot0Configs.kD = 0;

    turretMotor.getConfigurator().apply(turretMotorConfig);

    ZeroTurretEncoder();
  }

  private void ZeroTurretEncoder() {}

  @Override
  public boolean SetTurretAngle(double angle) {

    boolean reachedTarget =
        Math.abs(angle - turretMotor.getPosition().getValueAsDouble())
            <= Constants.Turret.motorAngleThreshold;
    ;

    if (reachedTarget) {
      return true;
    }

    turretMotor.setControl(new MotionMagicVoltage(angle));

    turretAngle = angle;

    return false;
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {}
}
