package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;

public class SpindexerIOReal implements SpindexerIO {
  private final TalonFX spindexerMotor = new TalonFX(12);
  TalonFXConfiguration spindexerMotorConfig = new TalonFXConfiguration();

  public SpindexerIOReal() {
    var slot0Configs = spindexerMotorConfig.Slot0;
    slot0Configs.kS = 0;
    slot0Configs.kV = 0;
    slot0Configs.kA = 0;
    slot0Configs.kP = 0;
    slot0Configs.kI = 0;
    slot0Configs.kD = 0;

    spindexerMotor.getConfigurator().apply(spindexerMotorConfig);
  }

  @Override
  public void SetSpindexerVelocity(AngularVelocity velocity) {
    spindexerMotor.setControl(new MotionMagicVelocityVoltage(velocity));
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.spindexerMotorVelocity = spindexerMotor.getVelocity().getValue();
  }
}
