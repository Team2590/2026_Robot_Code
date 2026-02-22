package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.TurretUtil;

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

  public void setPositionDegreesFieldRelative(double positionDegrees) {
    turretIO.setPositionDegrees(TurretUtil.getSafeTurretAngleDeg(positionDegrees, getPositionDegreesRobotRelative()));
  }

  public double getPositionDegreesRobotRelative() {
    return inputs.positionDegrees;
  }

  public Rotation3d getTurretRotation3d() {
      return new Rotation3d(0,0,Units.degreesToRotations(getPositionDegreesRobotRelative()));
  }

  public boolean atTarget(){
    return Math.abs(inputs.positionDegrees - inputs.targetDegrees) <= 0.2;
  }

  public TurretIO getIO() {
    return turretIO;
  }
}
