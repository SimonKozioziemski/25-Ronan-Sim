package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.RobotModel;
import frc.robot.utils.RobotVisualizer;

public class Wrist extends SubsystemBase{
    private RobotVisualizer visualizer;
    private TalonFX motor = new TalonFX(13);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    private MotionMagicVoltage wristController = new MotionMagicVoltage(0);

    public Wrist (RobotVisualizer visualizer){
        this.visualizer = visualizer;
        configureMotors();
    }

    public Command setWristAngle(double degrees){
        return Commands.run(() -> motor.setControl(wristController.withPosition(Units.degreesToRadians(degrees))), this);
    }

    public void simulationPeriodic(){
        visualizer.set(RobotModel.Signal.WRIST, motor.getClosedLoopReference().getValueAsDouble());
    }

    private void configureMotors(){
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 180;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = 0;
        motorConfig.Slot0.kP = 0.01;
        motorConfig.Slot0.kI = 0.0;
        motorConfig.Slot0.kD = 0;
        motorConfig.Slot0.kS = 0.23;
        motorConfig.Slot0.kV = 0.008;
        motorConfig.Slot0.kA = 0.0;
        motorConfig.Slot0.kG = 0.0;
        motorConfig.MotionMagic.MotionMagicAcceleration = 10;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = 10;
        motorConfig.Feedback.FeedbackRotorOffset = 0;

        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = 40;
        motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        motorConfig.CurrentLimits.SupplyCurrentLimit = 40;
        motor.getConfigurator().apply(motorConfig);
    }
    
}
