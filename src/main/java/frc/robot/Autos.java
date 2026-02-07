package frc.robot;

import choreo.auto.AutoFactory;
import choreo.auto.AutoChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import lombok.Getter;

public class Autos {
    @Getter
    private final AutoFactory autoFactory;
    @Getter
    private final AutoChooser autoChooser;

    public Autos() {
        autoFactory = new AutoFactory(
                () -> RobotState.getDrive().getPose(),
                pose -> RobotState.getDrive().setPose(pose),
                RobotState.getDrive()::followTrajectory,
                true,
                RobotState.getDrive());

        autoChooser = new AutoChooser();
        autoChooser.addCmd("New Path Auto", this::newPathAuto);
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    public Command newPathAuto() {
        return Commands.sequence(
                autoFactory.resetOdometry("NewPath"),
                autoFactory.trajectoryCmd("NewPath"));
    }

    public Command getSelectedCommand() {
        return autoChooser.selectedCommand();
    }
}
