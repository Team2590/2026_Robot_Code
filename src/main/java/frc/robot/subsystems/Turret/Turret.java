package frc.robot.subsystems.Turret;

import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.util.NemesisMathUtil;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

// spotless:off
public class Turret extends SubsystemBase {
  public TurretIO TurretIO;

  public Command runTurretUntilHasFuel(double voltage) {
    return runEnd(
            () -> {
              // System.out.println("Starting the turret command now!");
              TurretIO.setVoltage(voltage);
            },
            () -> {
              // System.out.println("Stopping the turret command now!");
              TurretIO.stop();
            })
        .until(() -> hasFuel())
        .withName("Run turret");
  }

  public Command runTurretVoltage(double voltage) {
    return runEnd(() -> TurretIO.setVoltage(voltage), TurretIO::stop)
        .withName("Run Turret Voltage");
  }

}
// spotless:on
