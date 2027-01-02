// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import first.robot.constants.RobotConstants.GameConstants;
import first.robot.constants.RobotConstants.GameConstants.AutonSides;

public class Elastic {
    // private SendableChooser<TeamColors> teamChooser;
    private Field2d field;
    private Selectable<AutonSides> autonSideChooser;
    private Selectable<Alliance> allianceChooser;
    private Selectable<Command> autoChooser;


    public Elastic() {
        /* This is a dropdown menu on the SmartDashboard that allows the user to select whether 
        the auton is on the left (default) or the right side of the field.
        */
        field = new Field2d();
        Telemetry.log("Elastic/Field", field);

        autonSideChooser = new Selectable<>();
        autonSideChooser.add(AutonSides.Left.name(), AutonSides.Left);
        autonSideChooser.add(AutonSides.Right.name(), AutonSides.Right);
        autonSideChooser.setDefault(GameConstants.autonSide.name());
        Tunables.publish("Auton Side Chooser", allianceChooser);

        // Allow selection of alliance on Elastic
        allianceChooser = new Selectable<>();
        allianceChooser.add("Blue", Alliance.BLUE);
        allianceChooser.add("Red", Alliance.RED);
        allianceChooser.setDefault(GameConstants.teamColor == Alliance.BLUE ? "Blue" : "Red");
        Tunables.publish("Team Color", allianceChooser);

        // Init auto chooser to be empty
        autoChooser = new Selectable<Command>();
        autoChooser.add("None", Command.noRequirements(null).named("Empty Auton Command"));
        
        // Initialize fields, because otherwise they're only updated when teleop is enabled
        // e.g. this.putNumber("FlywheelVelocityTarget", 0);
    }

    /*

    // TODO: replace with Tunables API

    public void putNumber(String key, double value) {
        SmartDashboard.putNumber(key, value);
    }

    public double readNumber(String key) {
        return SmartDashboard.getNumber(key, 0);
    }

    public void putBoolean(String key, boolean value) {
        SmartDashboard.putBoolean(key, value);
    }

    public boolean readBoolean(String key) {
        return SmartDashboard.getBoolean(key, false);
    }

    public void putString(String key, String value) {
        SmartDashboard.putString(key, value);
    }
    */

    /** Gets the selected team color from the driver station */
    public Alliance getSelectedTeamColor() {
        return allianceChooser.getSelected();
    }

    public void updateField(Pose2d robotPose) {
        field.setRobotPose(robotPose);
    }

    /** Returns true to mirror the auton from the left side to the right side
     * when in autonomous mode and the auton is selected as mirrored to the right side */
    public boolean getPathPlannerMirrored() {
        return RobotBase.isAutonomous() && autonSideChooser.getSelected().isRightSide; //(GameConstants.autonSide == AutonSides.Right);
    }

    /** Build the auto chooser and send it to Elastic after the AutoBuilder has been configured. */
    public void buildAutoChooser() {
        // TODO: uncomment when PathPlanner vendordep is available
        // autoChooser = AutoBuilder.buildAutoChooser();
        Tunables.publish("Auto Chooser", autoChooser);
    }

    /** Returns the selected auto from the auto chooser. */
    public Command getSelectedAutonomousCommand() {
        return autoChooser.getSelected();
    }
}