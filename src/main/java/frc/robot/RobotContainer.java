// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder; // PATHPLANNER ADD

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.Field2d; // FIELD ADD
import edu.wpi.first.networktables.NetworkTableInstance; // LIMELIGHT ADD

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.networktables.NetworkTableEntry;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {

    private double MaxSpeed = 0.6 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.35).in(RadiansPerSecond); // 3/4 rotation/sec

    /* Setting up bindings for necessary control of the swerve drive platform */
    //CONTATSTANT THAT CHNAGED FEILD OR ROBTO CENTRIC
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // -------- DASHBOARD ADDITIONS --------
    private final SendableChooser<Command> pathChooser = AutoBuilder.buildAutoChooser();
    private final Field2d field = new Field2d();
    private NetworkTableEntry redAllianceToggle;
    // -------------------------------------

    public RobotContainer() {
        configureBindings();
        configureShuffleboard(); // DASHBOARD ADD
    }

    // -------- DASHBOARD SETUP --------
    private void configureShuffleboard() {

        // PathPlanner chooser
        Shuffleboard.getTab("Autonomous")
            .add("PathPlanner Auto", pathChooser)
            .withWidget(BuiltInWidgets.kComboBoxChooser)
            .withPosition(0, 0)
            .withSize(2, 1);

        // Field visualization
        Shuffleboard.getTab("Driver")
            .add("Field", field)
            .withPosition(0, 0)
            .withSize(6, 4);

        // Gyro heading display
        Shuffleboard.getTab("Driver")
            .addNumber("Heading", () ->
                drivetrain.getState().Pose.getRotation().getDegrees())
            .withPosition(6, 0)
            .withSize(2, 1);

        // Limelight values
        Shuffleboard.getTab("Vision")
            .addNumber("Target X", () ->
                NetworkTableInstance.getDefault().getTable("limelight").getEntry("tx").getDouble(0));

        Shuffleboard.getTab("Vision")
            .addNumber("Target Y", () ->
                NetworkTableInstance.getDefault().getTable("limelight").getEntry("ty").getDouble(0));

        Shuffleboard.getTab("Vision")
            .addBoolean("Has Target", () ->
                NetworkTableInstance.getDefault().getTable("limelight").getEntry("tv").getDouble(0) == 1);
    }
    // ----------------------------------

    private void configureBindings() {
        // Note that X is forward, Y is left according to WPILib convention.
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate)
            )
        );

        // Idle while disabled so brake mode stays active
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset field-centric heading
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);

        // Update Field2d pose automatically
        drivetrain.registerTelemetry(state -> field.setRobotPose(state.Pose));
    }

    public Command getAutonomousCommand() {
        // Now runs whatever PathPlanner auto is selected
        return pathChooser.getSelected();
    }
}