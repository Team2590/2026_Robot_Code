package frc.robot.subsystems.hood;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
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

  public Command setPositionDegrees(double degrees) {
    return runEnd(() -> io.setPositionDegrees(degrees), io::stop)
        .withName("Set Position Degrees");
  }

  public void setPositionMethod(double degrees) {
    io.setPositionDegrees(degrees);
  }
}