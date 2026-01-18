package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Turret extends SubsystemBase {
  public TurretIO turretIO;
  private TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

  public Turret(TurretIO turretIO) {
    this.turretIO = turretIO;
  }

  @Override
  public void periodic() {
    turretIO.updateInputs(inputs);
    Logger.processInputs("Turret", inputs);
  }

  public Command setPosition(double position) {
    return runOnce(() -> turretIO.setPositionDegrees(position));
  }

  public double getPositionDegrees() {
    return Units.radiansToDegrees(inputs.positionRads);
  }
}
