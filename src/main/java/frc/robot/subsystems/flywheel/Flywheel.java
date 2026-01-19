package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase {
  public FlywheelIO flywheelIOTop;
  public FlywheelIO flywheelIOBottom;
  private FlywheelIOInputsAutoLogged inputsTop = new FlywheelIOInputsAutoLogged();
  private FlywheelIOInputsAutoLogged inputsBottom = new FlywheelIOInputsAutoLogged();


  public Flywheel(FlywheelIO flywheelIOTop, FlywheelIO flywheelIOBottom) {
    this.flywheelIOTop = flywheelIOTop;
    this.flywheelIOBottom = flywheelIOBottom;
  }

  @Override
  public void periodic() {
    flywheelIOTop.updateInputs(inputsTop);
    Logger.processInputs("FlywheelTop", inputsTop);
    flywheelIOBottom.updateInputs(inputsBottom);
    Logger.processInputs("FlywheelBottom", inputsBottom);
  }

  public Command runFlywheelTopRPM(double rpm) {
    return runEnd(() -> flywheelIOTop.setRPM(rpm), flywheelIOTop::stop)
        .withName("Run Flywheel Tops RPM");
  }

  public Command runFlywheelBottom(double rpm) {
    return runEnd(() -> flywheelIOBottom.setRPM(rpm), flywheelIOBottom::stop)
        .withName("Run Flywheel Bottom RPM");
  }

  public double getRPMTop() {
    return Units.radiansPerSecondToRotationsPerMinute(inputsTop.velocityRadsPerSec);
  }
  
  public double getRPMBottom() {
    return Units.radiansPerSecondToRotationsPerMinute(inputsBottom.velocityRadsPerSec);
  }
}
