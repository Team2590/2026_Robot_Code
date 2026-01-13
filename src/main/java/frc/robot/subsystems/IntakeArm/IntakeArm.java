package frc.robot.subsystems.IntakeArm;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeArm extends SubsystemBase {

  private final IntakeArmIO intakeArmIO;
  private final IntakeArmIO.IntakeArmIOInputs inputs;

  public IntakeArm(IntakeArmIO intakeArmIO) {

    this.intakeArmIO = intakeArmIO;
    inputs = new IntakeArmIO.IntakeArmIOInputs();

  }

  public void armUp() {
    intakeArmIO.setVoltage(-1.0);
  }

  public void armDown() {
    intakeArmIO.setVoltage(1.0);
  }

  public void stop() {
    intakeArmIO.stop();
  }

  @Override
  public void periodic() {
    intakeArmIO.updateInputs(inputs);
  }
} 
