package frc.robot.subsystems.hood;

import com.ctre.phoenix6.hardware.TalonFX;
public class HoodIOTalonFX implements HoodIO{
    private TalonFX motor;

    public HoodIOTalonFX(){
        motor = new TalonFX();
    }

    public void open(double voltage){
        motor.setVoltage(voltage);
    }

    public void close(double voltage){
        motor.setVoltage(-voltage);
    }


}