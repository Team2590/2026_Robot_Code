package frc.robot;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.subsystems.intake.Intake;
import lombok.Getter;
import frc.robot.subsystems.intake.IntakeIOSim;

public class RobotState {
    @Getter
    private static Intake intake;

    public RobotState() {
        switch (Constants.currentMode) {
            case MILANO:
                intake = null;
            case SIM:
                intake = new Intake(new IntakeIOSim(DCMotor.getFalcon500(1), 1, 1));
        }
    }
}