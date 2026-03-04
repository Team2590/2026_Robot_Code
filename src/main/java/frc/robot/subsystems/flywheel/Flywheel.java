package frc.robot.subsystems.flywheel;

import org.littletonrobotics.junction.Logger;
import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class Flywheel extends SubsystemBase {
  public FlywheelIO flywheelIO;
  private FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

  private final SysIdRoutine sysIdRoutine;

  public Flywheel(FlywheelIO flywheelIO) {
    this.flywheelIO = flywheelIO;

    sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Units.Volts.of(4),
            null,
            (state) -> SignalLogger.writeString("state", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            (volts) -> flywheelIO.setVoltage(volts.in(Units.Volts)),
            null,
            this
        )
    );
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

  public Command sysIdQuasistaticForward() {
    return sysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward);
  }

  public Command sysIdQuasistaticReverse() {
    return sysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse);
  }

  public Command sysIdDynamicForward() {
    return sysIdRoutine.dynamic(SysIdRoutine.Direction.kForward);
  }

  public Command sysIdDynamicReverse() {
    return sysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse);
  }
}