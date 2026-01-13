package frc.robot.subsystems.IntakeArm;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;


public class IntakeArmIOTalonFX implements IntakeArmIO {

    private TalonFX motor;
    Slot0Configs slot0 = new Slot0Configs();

    public IntakeArmIOTalonFX() {
        motor = new TalonFX(0);
    }

    public void setVoltage(double voltage) {
        motor.setVoltage(voltage);
    }

    public void stop() {
        motor.setVoltage(0.0);
    }

    public void setPosition(double pos) {
        motor.setPosition(pos);
    }
    
    public double getRotationCount() {
        return motor.getPosition().getValueAsDouble();
    }

    public void resetRotationCount() {
        motor.setPosition(0);
    }

    @Override
    public void updateInputs(IntakeArmIOInputs inputs) {
       inputs.velocityRadsPerSec = motor.getVelocity().getValueAsDouble();
        inputs.appliedVoltage = motor.getMotorVoltage().getValueAsDouble();
        inputs.supplyCurrentAmps = motor.getSupplyCurrent().getValueAsDouble();
        inputs.torqueCurrentAmps = motor.getTorqueCurrent().getValueAsDouble();
        inputs.tempCelsius = motor.getDeviceTemp().getValueAsDouble();
        inputs.rotationCount = motor.getPosition().getValueAsDouble();
    }
}