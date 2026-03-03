package frc.robot.subsystems;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ClimberSubsystem extends SubsystemBase {

    private final TalonFX climberMotor;
    private final Servo climberLatchServo;

    private final DutyCycleOut dutyRequest = new DutyCycleOut(0).withEnableFOC(true);

    public ClimberSubsystem() {
        climberMotor = new TalonFX(Constants.CanIds.CLIMBER_MOTOR, Constants.CanBus.RIO);
        climberLatchServo = new Servo(Constants.PwmPorts.CLIMBER_LATCH_SERVO);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = 80;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 120;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        climberMotor.getConfigurator().apply(config);

        // Start engaged; driver can flip latch manually with bumper bindings.
        engageLatch();
    }

    public void run(double percent) {
        if (Math.abs(percent) < 0.01) {
            stopMotor();
            return;
        }

        climberMotor.setControl(dutyRequest.withOutput(MathUtil.clamp(percent, -1.0, 1.0)));
    }

    public void stopMotor() {
        climberMotor.setControl(dutyRequest.withOutput(0.0));
    }

    // Backwards-compatible alias used by older call sites.
    public void stopAndHold() {
        stopMotor();
    }

    public void engageLatch() {
        climberLatchServo.set(Constants.Climber.LATCH_ENGAGED_POSITION);
    }

    public void disengageLatch() {
        climberLatchServo.set(Constants.Climber.LATCH_DISENGAGED_POSITION);
    }

    public boolean isLatchEngaged() {
        double current = climberLatchServo.get();
        double target = Constants.Climber.LATCH_ENGAGED_POSITION;
        return Math.abs(current - target) < 0.02;
    }

    public double getPosition() {
        return climberMotor.getPosition().getValueAsDouble();
    }

    public double getPositionDegrees() {
        return getPosition() * 360.0;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Aux/Climber/PositionRot", getPosition());
        SmartDashboard.putNumber("Aux/Climber/PositionDeg", getPositionDegrees());
    }
}
