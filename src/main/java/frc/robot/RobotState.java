package frc.robot;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.subsystems.intake.Intake;
import lombok.Getter;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake_arm.IntakeArm;
import frc.robot.subsystems.intake_arm.IntakeArmIOSim;

public class RobotState {
    @Getter
    private static Intake intake;

    @Getter
    private static IntakeArm intakeArm;

    public RobotState() {
        switch (Constants.currentMode) {
            case MILANO:
                intake = null;
                intakeArm = null;
                break;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
                intakeArm = new IntakeArm(new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1),
                        new IntakeArmIOSim(DCMotor.getFalcon500(1), 1, 1));
                break;
        }
    }
}