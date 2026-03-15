package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.turret.TurretIO.TurretIOInputs;
import frc.robot.util.TurretUtil;

public class Turret extends SubsystemBase {
  public TurretIO turretIO;
  private TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

  private final Timer periodicTimer = new Timer();
  private double periodicMinSeconds = Double.POSITIVE_INFINITY;
  private double periodicMaxSeconds = 0.0;
  private double periodicTotalSeconds = 0.0;
  private int periodicSamples = 0;

  public Turret(TurretIO turretIO) {
    this.turretIO = turretIO;
    periodicTimer.start();
  }

  @Override
  public void periodic() {
    periodicTimer.restart();

    turretIO.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);

    double elapsed = periodicTimer.get();
    periodicMinSeconds = Math.min(periodicMinSeconds, elapsed);
    periodicMaxSeconds = Math.max(periodicMaxSeconds, elapsed);
    periodicTotalSeconds += elapsed;
    periodicSamples++;
    if (periodicSamples % 50 == 0) {
      double avg = periodicTotalSeconds / periodicSamples;
      Logger.recordOutput("Perf/TurretPeriodic/LastSeconds", elapsed);
      Logger.recordOutput("Perf/TurretPeriodic/MinSeconds", periodicMinSeconds);
      Logger.recordOutput("Perf/TurretPeriodic/MaxSeconds", periodicMaxSeconds);
      Logger.recordOutput("Perf/TurretPeriodic/AvgSeconds", avg);
    }
  }

  public void setPositionDegreesFieldRelative(double positionDegrees) {
    turretIO.setPositionDegrees(TurretUtil.getSafeTurretAngleDeg(positionDegrees, getPositionDegreesRobotRelative()));
  }

  public double getPositionDegreesRobotRelative() {
    return inputs.positionDegrees;
  }

  public Rotation3d getTurretRotation3d() {
      return new Rotation3d(0,0,Units.degreesToRadians(getPositionDegreesRobotRelative()));
  }

  public boolean atTarget(){
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) <= 0.2;
  }

  public void setVoltage(double voltage) {
    turretIO.setVoltage(voltage);
  }

  public double getCharacterizationVelocity() {
    return inputs.velocityRotationsPerSec;
  }

  public TurretIO getIO() {
    return turretIO;
  }
}
