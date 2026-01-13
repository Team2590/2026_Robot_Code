package frc.robot.subsystems.IntakeArm;

public interface IntakeArmIO {

    public static class IntakeArmIOInputs {
        public boolean connected = false;
        public double positionRads = 0.0;
        public double velocityRadsPerSec = 0.0;
        public double appliedVoltage = 0.0;
        public double supplyCurrentAmps = 0.0;
        public double torqueCurrentAmps = 0.0;
        public double tempCelsius = 0.0;
        public double rotationCount = 0.0;
    }

    public void updateInputs(IntakeArmIOInputs inputs);
    public void setVoltage(double voltage);
    public void stop();
    public void setPosition(double position);
    public void resetRotationCount();
    public double getRotationCount();
}
