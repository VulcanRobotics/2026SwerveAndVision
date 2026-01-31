package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

public class ShooterIOReal implements ShooterIO {
  TalonFX shooterMotor = new TalonFX(15);

  TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  double shooterMotorSpeed = 0.0;
  double shooterMotorVelocity = 0.0;

  public ShooterIOReal() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = 0;
    slot0Configs.kV = 0;
    slot0Configs.kA = 0;
    slot0Configs.kP = 0;
    slot0Configs.kI = 0;
    slot0Configs.kD = 0;

    shooterMotor.getConfigurator().apply(motorConfig);
  }

  @Override
  public void SetShooterSpeed(double speed) {
    shooterMotor.set(speed);
    shooterMotorSpeed = speed;
  }

  @Override
  public void SetShooterVelocity(double vel) {
    shooterMotor.setControl(new MotionMagicVelocityVoltage(vel / 60));
    shooterMotorVelocity = vel;
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.shooterMotorSpeed = shooterMotorSpeed;
    inputs.shooterMotorVelocity = shooterMotorVelocity;
  }
}
