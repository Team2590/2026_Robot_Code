package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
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

  public Command runFlywheelVoltage(double voltage) {
    return runEnd(() -> flywheelIO.setVoltage(voltage), flywheelIO::stop)
        .withName("Run Flywheel Voltage");
  }

  public double getRPM(){
    return Units.rotationsPerMinuteToRadiansPerSecond(inputs.velocityRadsPerSec);
  }
}

