package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase {
  public FlywheelIO flywheelIOTopspin;
  public FlywheelIO flywheelIOBackspin;
  private FlywheelIOInputsAutoLogged inputsTopspin = new FlywheelIOInputsAutoLogged();
  private FlywheelIOInputsAutoLogged inputsBackspin = new FlywheelIOInputsAutoLogged();


  public Flywheel(FlywheelIO flywheelIOTopspin, FlywheelIO flywheelIOBackspin) {
    this.flywheelIOTopspin = flywheelIOTopspin;
    this.flywheelIOBackspin = flywheelIOBackspin;
  }

  @Override
  public void periodic() {
    flywheelIOTopspin.updateInputs(inputsTopspin);
    Logger.processInputs("Flywheel0", inputsTopspin);
    flywheelIOBackspin.updateInputs(inputsBackspin);
    Logger.processInputs("Flywheel1", inputsBackspin);
  }

  public Command runFlywheelTopspinRPM(double rpm) {
    return runEnd(() -> flywheelIOTopspin.setRPM(rpm), flywheelIOTopspin::stop)
        .withName("Run Flywheel Topspin RPM");
  }

  public Command runFlywheelBackspinRPM(double rpm) {
    return runEnd(() -> flywheelIOBackspin.setRPM(rpm), flywheelIOBackspin::stop)
        .withName("Run Flywheel Backspin RPM");
  }

  public double getRPMTopspin() {
    return Units.radiansPerSecondToRotationsPerMinute(inputsTopspin.velocityRadsPerSec);
  }
  
  public double getRPMBackspin() {
    return Units.radiansPerSecondToRotationsPerMinute(inputsBackspin.velocityRadsPerSec);
  }

  public void runFlywheelTopspinRPMMethod(double rpm) {
    flywheelIOTopspin.setRPM(rpm);
  }

  public void runFlywheelBackspinRPMMethod(double rpm) {
    flywheelIOBackspin.setRPM(rpm);
  }
}
