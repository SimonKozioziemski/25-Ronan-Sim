package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import dev.doglog.DogLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.RobotModel;
import frc.robot.utils.RobotVisualizer;

public class Elevator extends SubsystemBase{
    private RobotVisualizer visualizer;
    private TalonFX motor1 = new TalonFX(10);
    private TalonFX motor2 = new TalonFX(11);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    private MotionMagicVoltage elevatorController = new MotionMagicVoltage(0);

    public Elevator (RobotVisualizer visualizer){
        this.visualizer = visualizer;
        configureMotors();
    }

    public Command setElevatorPosition(double positionMeters){
        return Commands.run(() -> {
            motor2.setControl(new Follower(11, MotorAlignmentValue.Aligned));
            motor1.setControl(elevatorController.withPosition(positionMeters));
        });

    }

    public void simulationPeriodic(){
        visualizer.set(RobotModel.Signal.ELEVATOR, -motor1.getClosedLoopReference().getValueAsDouble());
        DogLog.log("elevator position", motor1.getClosedLoopReference().getValueAsDouble());
    }

    private void configureMotors(){
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = 0.6731;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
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
        motor1.getConfigurator().apply(motorConfig);
        motor2.getConfigurator().apply(motorConfig);
    }
    
}
