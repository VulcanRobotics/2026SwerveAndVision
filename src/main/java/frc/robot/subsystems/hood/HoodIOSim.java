package frc.robot.subsystems.hood;

public class HoodIOSim implements HoodIO {

    public HoodIOSim() {
    }
    
    @Override
    public void updateInputs(HoodIOInputs inputs) {
         inputs.hoodMotorSpeed = 0;
         inputs.hoodMotorTargetPostion = 0;
         inputs.hoodMotorActualPosition = 0;
    }

    @Override
    public void SetHoodPosition(double position) {
    }

}
