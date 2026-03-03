package frc.robot;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.commands.AlignToClimbPostCommand;
import frc.robot.commands.AlignToFuelHubCommand;
import frc.robot.commands.DriveToClimbDistanceCommand;
import frc.robot.commands.RunIntakeAndConveyorCommand;
import frc.robot.commands.ShootFromDistanceCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.BlinkinLedSubsystem;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ClimbVisionSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeArmSubsystem;
import frc.robot.subsystems.IntakeRollerSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class RobotContainer {

    /* ================= CONTROLLER ================= */
    private final CommandXboxController driverController =
            new CommandXboxController(0);
    private final CommandXboxController auxController =
            new CommandXboxController(1);

    /* ================= DRIVETRAIN ================= */
    public final CommandSwerveDrivetrain drivetrain =
            TunerConstants.createDrivetrain();
    private final IntakeArmSubsystem intakeArm =
            new IntakeArmSubsystem();
    private final IntakeRollerSubsystem intakeRoller =
            new IntakeRollerSubsystem();
    private final ShooterFlywheelSubsystem shooterFlywheel =
            new ShooterFlywheelSubsystem();
    private final ConveyorSubsystem conveyor =
            new ConveyorSubsystem();
    private final ClimberSubsystem climber =
            new ClimberSubsystem();
    private final ClimbVisionSubsystem climbVision =
            new ClimbVisionSubsystem();
    private final BlinkinLedSubsystem ledSubsystem =
            new BlinkinLedSubsystem();
    private final Telemetry telemetry =
            new Telemetry(Constants.RobotContainer.MAX_SPEED);

    /* ================= DRIVE REQUEST ================= */
    private final SwerveRequest.FieldCentric driveRequest =
            new SwerveRequest.FieldCentric()
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    /* ================= HEADING CONTROL ================= */
    private final PIDController headingPID =
            new PIDController(5.0, 0.0, 0.1);

    private boolean orbitMode = false;
    private boolean snapMode  = false;
    private double snapTarget = 0.0;

    public RobotContainer() {

        headingPID.enableContinuousInput(-Math.PI, Math.PI);

        configureBindings();
    }

    private void configureBindings() {
        /* ================= INTAKE ARM DEFAULT MANUAL (AUX RIGHT STICK Y) ================= */
        intakeArm.setDefaultCommand(
                intakeArm.run(() -> {
                    double manualPercent = applyDeadband(-auxController.getRightY())
                            * Constants.RobotContainer.INTAKE_ARM_MANUAL_SCALE;

                    if (Math.abs(manualPercent) > 0.0) {
                        intakeArm.manualMove(manualPercent);
                    } else {
                        intakeArm.setPosition(intakeArm.getPosition());
                    }
                })
        );

        /* ================= DEFAULT DRIVE ================= */
        drivetrain.setDefaultCommand(
                drivetrain.run(() -> {

                    double vx = applyDeadband(-driverController.getLeftY())
                            * Constants.RobotContainer.MAX_SPEED;
                    double vy = applyDeadband(-driverController.getLeftX())
                            * Constants.RobotContainer.MAX_SPEED;

                    double omega;

                    if (orbitMode) {
                        omega = calculateOrbitOmega();
                    }
                    else if (snapMode) {
                        omega = calculateSnapOmega();
                    }
                    else {
                        omega = applyDeadband(-driverController.getRightX())
                                * Constants.RobotContainer.MAX_ROT;
                    }

                    drivetrain.setControl(
                            driveRequest
                                    .withVelocityX(vx)
                                    .withVelocityY(vy)
                                    .withRotationalRate(omega)
                    );
                })
        );

        /* ================= ORBIT (Hold A) ================= */
        driverController.a().whileTrue(
                Commands.startEnd(
                        () -> {
                            orbitMode = true;
                            snapMode = false;
                            headingPID.reset();
                        },
                        () -> orbitMode = false
                )
        );

        /* ================= SNAP (POV) ================= */
        driverController.povUp().onTrue(Commands.runOnce(() -> setSnap(0)));
        driverController.povRight().onTrue(Commands.runOnce(() -> setSnap(90)));
        driverController.povDown().onTrue(Commands.runOnce(() -> setSnap(180)));
        driverController.povLeft().onTrue(Commands.runOnce(() -> setSnap(270)));

        /* ================= MANUAL SQUARE TO HUB (Hold X) ================= */
        driverController.x().whileTrue(
                new AlignToFuelHubCommand(drivetrain).repeatedly()
        );

        /* ================= CLIMB POST ALIGN (Hold Y) ================= */
        driverController.y().whileTrue(
                new AlignToClimbPostCommand(drivetrain, climbVision, ledSubsystem).repeatedly()
        );

        /* ================= CLIMBER DRIVE CONTROL (DRIVER RT/LT) ================= */
        driverController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND)
                .or(driverController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND))
                .whileTrue(
                        Commands.runEnd(
                                () -> climber.run(getDriverClimberPercent()),
                                climber::stopMotor,
                                climber
                        )
                );

        /* ================= CLIMBER LATCH (DRIVER BUMPERS) ================= */
        driverController.leftBumper().onTrue(
                Commands.runOnce(climber::disengageLatch, climber)
        );
        driverController.rightBumper().onTrue(
                Commands.runOnce(climber::engageLatch, climber)
        );

        /* ================= VARIABLE INTAKE/CONVEYOR (AUX TRIGGERS) ================= */
        auxController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND)
                .or(auxController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND))
                .whileTrue(
                        new RunIntakeAndConveyorCommand(
                                intakeRoller,
                                conveyor,
                                this::getIntakeTriggerPercent,
                                this::getIntakeTriggerPercent
                        )
        );

        /* ================= MANUAL SHOOT/FEED (AUX BUMPERS) ================= */
        auxController.rightBumper().whileTrue(
                Commands.startEnd(
                        () -> shooterFlywheel.setTargetRPM(Constants.RobotContainer.TEST_SHOOT_RPM),
                        shooterFlywheel::stop,
                        shooterFlywheel
                )
        );

        auxController.leftBumper().whileTrue(
                Commands.startEnd(
                        () -> conveyor.run(Constants.RobotContainer.SHOOT_CONVEYOR_PERCENT),
                        conveyor::stop,
                        conveyor
                )
        );

        /* ================= INTAKE ARM PRESETS (AUX X/Y) ================= */
        auxController.y().onTrue(
                Commands.runOnce(
                        () -> intakeArm.setPosition(
                                Constants.RobotContainer.INTAKE_ARM_TOP_POSITION_DEG / 360.0),
                        intakeArm
                )
        );

        auxController.x().onTrue(
                Commands.runOnce(
                        () -> intakeArm.setPosition(
                                Constants.RobotContainer.INTAKE_ARM_BOTTOM_POSITION_DEG / 360.0),
                        intakeArm
                )
        );

        /* ================= CLIMB DISTANCE DRIVE (AUX OPTIONS) ================= */
        auxController.start().onTrue(
                new DriveToClimbDistanceCommand(
                        drivetrain,
                        climbVision,
                        Constants.Vision.Climb.TARGET_DISTANCE_METERS
                )
        );

        // Old trigger shooter bindings (commented out so triggers can control intake):
        // auxController.leftTrigger(0.25).whileTrue(
        //         Commands.sequence(
        //                 new AlignToFuelHubCommand(drivetrain)
        //                         .withTimeout(FUEL_HUB_ALIGN_TIMEOUT_SEC),
        //                 new ShootFromDistanceCommand(
        //                         shooterFlywheel,
        //                         conveyor,
        //                         this::getDistanceToFuelHubMeters,
        //                         SHOOT_CONVEYOR_PERCENT
        //                 )
        //         )
        // );
        //
        // auxController.rightTrigger(0.25).whileTrue(
        //         Commands.startEnd(
        //                 () -> shooterFlywheel.setTargetRPM(TEST_SHOOT_RPM),
        //                 shooterFlywheel::stop,
        //                 shooterFlywheel
        //         )
        // );
    }

    /* ================= ORBIT LOGIC ================= */

    private double calculateOrbitOmega() {

        Pose2d cur = drivetrain.getPose();
        boolean isBlue = isBlueAlliance();

        double hubX = isBlue ? 4.5 : 12.0;
        double hubY = 3.0;

        double dx = hubX - cur.getX();
        double dy = hubY - cur.getY();

        double targetAngle = Math.atan2(dy, dx);

        return MathUtil.clamp(
                headingPID.calculate(
                        cur.getRotation().getRadians(),
                        targetAngle
                ),
                -Constants.RobotContainer.MAX_ROT, Constants.RobotContainer.MAX_ROT
        );
    }

    /* ================= SNAP LOGIC ================= */

    private void setSnap(double degrees) {
        // Keep target inside PID continuous-input bounds (-pi..pi)
        snapTarget = MathUtil.angleModulus(Math.toRadians(degrees));
        snapMode = true;
        orbitMode = false;
        headingPID.reset();
    }

    private double calculateSnapOmega() {

        double current = drivetrain.getPose().getRotation().getRadians();
        double error = MathUtil.angleModulus(snapTarget - current);

        double omega = headingPID.calculate(current, snapTarget);

        if (Math.abs(error) < Math.toRadians(2.0)) {
            snapMode = false;
            return 0.0;
        }

        return MathUtil.clamp(omega,
                -Constants.RobotContainer.MAX_ROT,
                Constants.RobotContainer.MAX_ROT);
    }

    /* ================= SUPPLIERS ================= */

    @SuppressWarnings("unused")
private DoubleSupplier driverX() {
        return () -> applyDeadband(-driverController.getLeftY())
                * Constants.RobotContainer.MAX_SPEED;
    }

    @SuppressWarnings("unused")
private DoubleSupplier driverY() {
        return () -> applyDeadband(-driverController.getLeftX())
                * Constants.RobotContainer.MAX_SPEED;
    }

    /* ================= HELPERS ================= */

    @SuppressWarnings("unused")
private Pose2d getAllianceOutpostPose() {
        return isBlueAlliance()
                ? Constants.RobotContainer.BLUE_OUTPOST
                : Constants.RobotContainer.RED_OUTPOST;
    }

    private boolean isBlueAlliance() {
        return DriverStation.getAlliance()
                .orElse(Alliance.Blue) == Alliance.Blue;
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < Constants.RobotContainer.DEADBAND ? 0.0 : value;
    }

    private double getIntakeTriggerPercent() {
        double forward = auxController.getRightTriggerAxis();
        double reverse = auxController.getLeftTriggerAxis();

        double net = forward - reverse;
        return Math.abs(net) < Constants.RobotContainer.TRIGGER_DEADBAND ? 0.0 : net;
    }

    private double getDriverClimberPercent() {
        double up = driverController.getRightTriggerAxis();
        double down = driverController.getLeftTriggerAxis();

        double net = (up - down) * Constants.RobotContainer.CLIMBER_MAX_OUTPUT;
        return Math.abs(net) < Constants.RobotContainer.TRIGGER_DEADBAND ? 0.0 : net;
    }

    private double getDistanceToFuelHubMeters() {
        Translation2d hubCenter = FieldGeometry.getFuelHubCenter();
        return drivetrain.getPose().getTranslation().getDistance(hubCenter);
    }

    public Command getAutonomousCommand() {
        return null;
    }

    public void updateTelemetry() {
        telemetry.telemeterize(drivetrain.getState());
    }

    public void setLedState(BlinkinLedSubsystem.LedState state) {
        ledSubsystem.setState(state);
    }
}
