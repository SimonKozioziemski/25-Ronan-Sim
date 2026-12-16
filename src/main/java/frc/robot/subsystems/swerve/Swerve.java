package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;

import dev.doglog.DogLog;
import dev.doglog.internal.tunable.Tunable;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
// import frc.robot.MotorTuner;
import frc.robot.generated.TunerConstants;
// import frc.robot.subsystems.vision.VisionSub;
// import frc.robot.subsystems.vision.VisionSub.VisionMeasurement;

public class Swerve extends CommandSwerveDrivetrain {

    private ProfiledPIDController rotationController;
    private SwerveRequest.FieldCentric swerveRequest = new SwerveRequest.FieldCentric();
    // private Supplier<ArrayList<VisionMeasurement>> visionSup;
    private final SwerveRequest.ApplyRobotSpeeds m_pathApplyRobotSpeeds = new SwerveRequest.ApplyRobotSpeeds();
    public static double MaxAngularRate = RotationsPerSecond.of(1.2).in(RadiansPerSecond); // 3/4 of a rotation per
    // second max
    public static double MaxSpeed = 0.75 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts
     private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 20% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive
    private DoubleSupplier rotationkPT = DogLog.tunable("rotationkP", 0.0);
    private DoubleSupplier rotationkDT = DogLog.tunable("rotationkD", 0.0);
    private DoubleSupplier rotationkVelT = DogLog.tunable("rotationkVel", 0.0);
    private DoubleSupplier rotationkAccelT = DogLog.tunable("rotationkAccel", 0.0);
    private Translation2d kBLUE_HUB = new Translation2d(4.626,4.029);
    private Translation2d kRED_HUB = new Translation2d(11.916, 4.029);



    public Swerve() {
        super(TunerConstants.DrivetrainConstants, TunerConstants.FrontLeft, TunerConstants.FrontRight,
                TunerConstants.BackLeft, TunerConstants.BackRight);
        // visionSup = visionEstimateSupplier;
        if (Utils.isSimulation()) {
            this.startSimThread();
        }
        this.register();
        rotationController = new ProfiledPIDController(0.5, 0, 0.001, new TrapezoidProfile.Constraints(340, 180));// change
        this.configureAutoBuilder();
                                                                                                                  // later
        rotationController.enableContinuousInput(-180, 180);// bc getDegrees is from -180 to 180
        // MotorTuner.NativeController.tunablePID("Rotation controller", rotationController);

    }

    public void periodic() {
        super.periodic();
        DogLog.log("Swerve/Robot Angle", this.getState().Pose.getRotation().getDegrees());
        DogLog.log("Swerve/Swerve Request", this.swerveRequest.RotationalRate);
        DogLog.log("Swerve/Rotation Controller Setpoint", this.rotationController.getSetpoint().position);
        DogLog.log("Swerve/Rotation Controller Goal", this.rotationController.getGoal().position);
        if(DriverStation.getAlliance().isPresent()){
            if(DriverStation.getAlliance().get() == Alliance.Blue){
                DogLog.log("Swerve/Distance to hub", this.getState().Pose.getTranslation().getDistance(kBLUE_HUB));
            }
            else{
                DogLog.log("Swerve/Distance to hub", this.getState().Pose.getTranslation().getDistance(kRED_HUB));
            }
        }

        // boolean addingValidVisionEstimates = false;
        // if(this.visionSup != null){
        //     for(VisionMeasurement measurement: this.visionSup.get()){
        //         addingValidVisionEstimates = true;
        //         addVisionMeasurement(measurement.pose(), measurement.timestampSeconds(), measurement.stdDevs());
        //     }
        // }
        // DogLog.forceNt.log("swerve/adding vision", addingValidVisionEstimates);


    }

    public double getDistanceToHub(){
        if(DriverStation.getAlliance().isPresent()){
            if(DriverStation.getAlliance().get() == Alliance.Blue){
                return this.getState().Pose.getTranslation().getDistance(kBLUE_HUB);
            }
            else{
                return this.getState().Pose.getTranslation().getDistance(kRED_HUB);
            }
        }
        return 0;
    }

    public Command defaultDriving(DoubleSupplier velocityX, DoubleSupplier velocityY, DoubleSupplier rotationalRate) {
        return this.applyRequest(
                () -> drive.withVelocityX(-(velocityX.getAsDouble() * Math.abs(velocityX.getAsDouble()) * MaxSpeed))
                        .withVelocityY(-velocityY.getAsDouble() * Math.abs(velocityY.getAsDouble()) * MaxSpeed)
                        .withRotationalRate(-rotationalRate.getAsDouble() * Math.abs(rotationalRate.getAsDouble())
                                * MaxAngularRate)).withName("Swerve default driving");// Drive
    }

    public Rotation2d getAngleToHub(Translation2d relativeTranslation, Optional<Alliance> alliance) {

        Translation2d hubPose = new Translation2d();
        Translation2d hubPoseBlue = new Translation2d(4.7, 4);
        Translation2d hubPoseRed = new Translation2d(12, 4);

        if (alliance.isPresent() && alliance.get() == Alliance.Red) {
            hubPose = hubPoseRed;
        } else {
            hubPose = hubPoseBlue;
        }


        DogLog.log("Swerve/Current Pose X", relativeTranslation.getX());
        DogLog.log("Swerve/Current Pose Y", relativeTranslation.getY());
        DogLog.log("Swerve/Hub Pose X ", hubPose.getX());
        DogLog.log("Swerve/Hub Pose Y ", hubPose.getY());
        DogLog.log("Swerve/Relative Pose X ", hubPose.getX()-relativeTranslation.getX());
        DogLog.log("Swerve/Relative Pose Y ", hubPose.getY()- relativeTranslation.getY());
        DogLog.log("Swerve/atan2 return value in radians", Math.atan2(hubPose.getY()-relativeTranslation.getY(), hubPose.getX()-relativeTranslation.getX()));

        return new Rotation2d(
                Math.atan2(hubPose.getY()-relativeTranslation.getY(), hubPose.getX()-relativeTranslation.getX()));

    }

    public Command rotateToAngle(Supplier<Rotation2d> goal, DoubleSupplier joystickY, DoubleSupplier joystickX) {
        return this.startRun(
                () -> rotationController.reset(
                        this.getState().Pose.getRotation().getDegrees(),
                        Units.radiansToDegrees(this.getState().Speeds.omegaRadiansPerSecond)),
                () -> {
                    this.setControl(
                            swerveRequest.withVelocityX(-joystickX.getAsDouble() * MaxSpeed * 0.6)
                                .withVelocityY(-joystickY.getAsDouble() * MaxSpeed * 0.6)
                                .withRotationalRate(
                                    rotationController.calculate(
                                            this.getState().Pose.getRotation().getDegrees(),
                                            goal.get().getDegrees())

                            ));
                    DogLog.log("Swerve/Rotation Setpoint", goal.get().getDegrees());

                });

    }
    //this.getState().Pose.getTranslation()

    public Command alignToHub(DoubleSupplier joystickY, DoubleSupplier joystickX) {
        return this.rotateToAngle(
            ()-> {
                return this.getAngleToHub(this.getState().Pose.getTranslation(), DriverStation.getAlliance());
            },
            joystickY,
            joystickX
        ).withName("Align to hub");
                
    }

     public void configureAutoBuilder() {
        PathPlannerLogging.setLogCurrentPoseCallback((pose) -> {
            DogLog.log("Pathplanner pose", pose);
        });
        PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
            DogLog.log("Pathplanner target", pose);
        });
        RobotConfig config;
        try {
            config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                    () -> new Pose2d(getState().Pose.getTranslation(), getState().Pose.getRotation()), // Supplier of
                                                                                                       // current robot
                                                                                                       // pose
                    this::resetPose, // Consumer for seeding pose against auto
                    () -> getState().Speeds, // Supplier of current robot speeds
                    // Consumer of ChassisSpeeds and feedforwards to drive the robot
                    (speeds, feedforwards) -> setControl(
                            m_pathApplyRobotSpeeds.withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))
                                    .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                                    .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())),

                    new PPHolonomicDriveController(
                            new PIDConstants(2.0, 0, 0),
                            new PIDConstants(5)),
                    config,
                    () -> DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red,

                    this);
        } catch (Exception e) {
            // Handle exception as needed
            e.printStackTrace();
        }
    }

}
