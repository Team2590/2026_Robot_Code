package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Hood extends SubsystemBase {
  private final HoodIO io;
  private HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

  public Hood(HoodIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hood", inputs);
  }

  public void setPositionDegrees(double degrees) {
    io.setPositionDegrees(degrees);
  }
  public boolean atTarget() {
    double targetDegrees = 0.0; // Initialize with a default value
        return Math.abs(inputs.positionDegrees - targetDegrees) <= 0.1;
  }
}