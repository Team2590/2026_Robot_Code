package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation3d;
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

  public Command setPosition(double positionDegrees) {
    return runOnce(() -> turretIO.setPositionDegrees(positionDegrees)).withName("Set Turret Position");
  }

  public double getPositionDegrees() {
    return inputs.positionDegrees;
  }

  public Rotation3d getTurretRotation3d() {
      return new Rotation3d(0,0,Units.degreesToRotations(getPositionDegrees()));
  }

  public boolean atTarget(){
    if (getPositionDegrees() <= (inputs.targetDegrees + 0.2) && getPositionDegrees() >= (inputs.targetDegrees - 0.2)){
      return true;
    }
    return false;
  }

}
