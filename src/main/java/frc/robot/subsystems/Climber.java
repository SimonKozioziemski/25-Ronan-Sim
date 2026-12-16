package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.utils.RobotVisualizer;

public class Climber extends SubsystemBase{
    private RobotVisualizer visualizer;
    private TalonFX motor = new TalonFX(14);

    public Climber (RobotVisualizer visualizer){
        this.visualizer = visualizer;
    }
}
