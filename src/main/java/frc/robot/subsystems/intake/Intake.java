package frc.robot.subsystems.intake;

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
public class Intake extends SubsystemBase {
  public IntakeIO intakeIO;
  private IntakeIOInputsAutoLogged intakeInputs = new IntakeIOInputsAutoLogged();
  private LoggedTunableNumber PROX_ONE_THRESHOLD = new LoggedTunableNumber("Intake/ProxOneThreshold", 600);
  private LoggedTunableNumber PROX_TWO_THRESHOLD = new LoggedTunableNumber("Intake/ProxTwoThreshold", 500);
  private LoggedTunableNumber LINEAR_FILTER_SAMPLES = new LoggedTunableNumber("Intake/LinearFilterSamples", 10);
  private LinearFilter proxOneFilter;
  private LinearFilter proxTwoFilter;
  private double proxOneFilteredData;
  private double proxTwoFilteredData;
  private AnalogInput proxOne = new AnalogInput(Constants.IntakeConstantsLeonidas.PROX_ONE_CHANNEL);
  private AnalogInput proxTwo = new AnalogInput(Constants.IntakeConstantsLeonidas.PROX_TWO_CHANNEL);



  @Override
  public void periodic() {
    intakeIO.updateInputs(intakeInputs);
    Logger.processInputs("Intake", intakeInputs);
    // intakeDisconnected.set(!intakeInputs.connected);

    proxOneFilteredData = proxOneFilter.calculate(proxOne.getValue());
    proxTwoFilteredData = proxTwoFilter.calculate(proxTwo.getValue());

    Logger.recordOutput("Intake/ProxOneFiltered", proxOneFilteredData);
    Logger.recordOutput("Intake/ProxTwoFiltered", proxTwoFilteredData);

    if (LINEAR_FILTER_SAMPLES.hasChanged(0)) {
      proxOneFilter = LinearFilter.movingAverage((int) LINEAR_FILTER_SAMPLES.get());
      proxTwoFilter = LinearFilter.movingAverage((int) LINEAR_FILTER_SAMPLES.get());
    }
  }



  public Command runIntakeUntilHasFuel(double voltage) {
    return runEnd(
            () -> {
              // System.out.println("Starting the intake command now!");
              intakeIO.setVoltage(voltage);
            },
            () -> {
              // System.out.println("Stopping the intake command now!");
              intakeIO.stop();
            })
        .until(() -> hasFuel())
        .withName("Run Intake");
  }

  public Command runIntakeVoltage(double voltage) {
    return runEnd(() -> intakeIO.setVoltage(voltage), intakeIO::stop)
        .withName("Run Intake Voltage");
  }


  @AutoLogOutput
  public boolean hasFuel() {
    return proxOneFilteredData > PROX_ONE_THRESHOLD.get() && proxTwoFilteredData > PROX_TWO_THRESHOLD.get();
  }

  @AutoLogOutput
  public boolean detectFuel() {
    return proxOneFilteredData > PROX_ONE_THRESHOLD.get() || proxTwoFilteredData > PROX_TWO_THRESHOLD.get();
  }
}
// spotless:on
