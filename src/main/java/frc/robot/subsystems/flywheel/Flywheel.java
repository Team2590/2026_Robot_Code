package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase {
  public FlywheelIO flywheelIO;
  private FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

  public Flywheel(FlywheelIO flywheelIO) {
    this.flywheelIO = flywheelIO;
  }

  @Override
  public void periodic() {
    flywheelIO.updateInputs(inputs);
    Logger.processInputs("Flywheel", inputs);
  }

  public void runFlywheelRPM(double rpm) {
    flywheelIO.setRPM(rpm);
  }

  public double getRPM() {
    return inputs.velocityRPM;
  }

  public boolean atTarget() {
    double tolerance = 50;
    return Math.abs(inputs.targetRPM - inputs.velocityRPM) <= tolerance;
  }

  public FlywheelIO getIO() {
    return flywheelIO;
  }

  public double getSupplyCurrentAmps() {
    return inputs.supplyCurrentAmps + inputs.followerSupplyCurrentAmps;
  }
}