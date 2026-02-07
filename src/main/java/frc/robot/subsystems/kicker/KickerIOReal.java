package frc.robot.subsystems.kicker;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;

public class KickerIOReal implements KickerIO {
  private final TalonFX motor = new TalonFX(13);

  TalonFXConfiguration kickerMotorConfig = new TalonFXConfiguration();

  public KickerIOReal() {
    var slot0Configs = kickerMotorConfig.Slot0;
    slot0Configs.kP = 0;
    slot0Configs.kI = 0;
    slot0Configs.kD = 0;
    slot0Configs.kS = 0;
    slot0Configs.kV = 0;
    slot0Configs.kA = 0;
    motor.getConfigurator().apply(kickerMotorConfig);
  }

  @Override
  public void SetKickerVelocity(AngularVelocity velocity) {
    motor.setControl(new MotionMagicVelocityVoltage(velocity));
  }

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    inputs.kickerMotorVelocity = motor.getVelocity().getValue();
  }
}
