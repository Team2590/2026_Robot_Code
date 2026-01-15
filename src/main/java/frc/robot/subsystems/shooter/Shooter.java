package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  
  // Shooter operating voltages
  private static final double FLYWHEEL_IDLE_VOLTAGE = 2.0;
  private static final double FLYWHEEL_SHOOT_VOLTAGE = 12.0;
  private static final double FEEDER_FEED_VOLTAGE = 8.0;
  private static final double FEEDER_REVERSE_VOLTAGE = -6.0;
  
  // Velocity thresholds (rad/s)
  private static final double FLYWHEEL_READY_THRESHOLD = 100.0; // ~955 RPM

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);
    
    // Log computed states
    Logger.recordOutput("Shooter/FlywheelRPM", 
        inputs.flywheelVelocityRadsPerSec * 60.0 / (2.0 * Math.PI));
    Logger.recordOutput("Shooter/FlywheelReady", isFlywheelReady());
    Logger.recordOutput("Shooter/FeederRPM", 
        inputs.feederVelocityRadsPerSec * 60.0 / (2.0 * Math.PI));
  }

  /**
   * Returns true if the flywheel is at shooting speed.
   */
  public boolean isFlywheelReady() {
    return Math.abs(inputs.flywheelVelocityRadsPerSec) >= FLYWHEEL_READY_THRESHOLD;
  }

  /**
   * Command to spin up the flywheel to idle speed.
   */
  public Command spinUpIdle() {
    return runEnd(
        () -> io.setFlywheelVoltage(FLYWHEEL_IDLE_VOLTAGE),
        io::stop)
    .withName("Shooter: Idle");
  }

  /**
   * Command to spin up the flywheel to full shooting speed.
   */
  public Command spinUpFull() {
    return runEnd(
        () -> io.setFlywheelVoltage(FLYWHEEL_SHOOT_VOLTAGE),
        io::stop)
    .withName("Shooter: Spin Up");
  }

  /**
   * Command to shoot: spins flywheel and feeds when ready.
   */
  public Command shoot() {
    return run(() -> {
      io.setFlywheelVoltage(FLYWHEEL_SHOOT_VOLTAGE);
      if (isFlywheelReady()) {
        io.setFeederVoltage(FEEDER_FEED_VOLTAGE);
      } else {
        io.setFeederVoltage(0.0);
      }
    })
    .finallyDo(io::stop)
    .withName("Shooter: Shoot");
  }

  /**
   * Command to manually run the feeder forward.
   */
  public Command feedManual() {
    return runEnd(
        () -> io.setFeederVoltage(FEEDER_FEED_VOLTAGE),
        io::stop)
    .withName("Shooter: Feed Manual");
  }

  /**
   * Command to reverse the feeder (unjam).
   */
  public Command reverseFeeder() {
    return runEnd(
        () -> io.setFeederVoltage(FEEDER_REVERSE_VOLTAGE),
        io::stop)
    .withName("Shooter: Reverse Feeder");
  }

  /**
   * Command to stop all shooter motors.
   */
  public Command stopShooter() {
    return runOnce(io::stop)
    .withName("Shooter: Stop");
  }

  /**
   * Command to reset the shot counter.
   */
  public Command resetCounter() {
    return runOnce(io::resetShotCounter)
    .withName("Shooter: Reset Counter");
  }

  /**
   * Returns the number of shots fired.
   */
  public int getShotsFired() {
    return inputs.shotsFired;
  }
}
