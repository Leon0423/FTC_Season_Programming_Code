package org.firstinspires.ftc.teamcode.Swerve.SolversLib.drivebase.swerve.coaxial;

import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.drivebase.RobotDrive;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.geometry.Vector2d;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.hardware.motors.CRServoEx;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.hardware.motors.Motor;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.Swerve.SolversLib.kinematics.wpilibkinematics.ChassisSpeeds;

public class CoaxialSwerveDrivetrain extends RobotDrive {
    private final CoaxialSwerveModule[] modules = new CoaxialSwerveModule[4];
    // Left-right c2c distance between pods
    private final double trackWidth;
    // Front-back c2c distance between pods
    private final double wheelBase;
    private final double maxSpeed; // max speed of robot in inches/second when all motors are set to max power, not to be confused with maxOutput which is a scalar from 0 to 1
    private final double maxAngularSpeed; // max speed of robot in radians/second when all motors are set to max power to spin the robot in place
    private ChassisSpeeds targetVelocity = new ChassisSpeeds();

    /**
     * The constructor for a standard coaxial swerve drivetrain in FTC, that has 4 motors and 4 Axon servos with their absolute encoders.
     *
     * @param trackWidth left-right center-to-center distance between pods
     * @param wheelBase front-back center-to-center distance between pods
     * @param maxSpeed the max speed of the robot in inches/second
     * @param swervoPIDFCoefficients the coefficients in order (P, I, D, F) for the swervo PIDF controller
     * @param motors the motors corresponding with the individual modules, starting from front-right going counterclockwise
     * @param swervos the swervos corresponding with the individual modules, starting from front-right going counterclockwise, and properly constructed with absolute encoders and their offsets so that the wheel/pod moves the robot forward with a positive motor power when the returned angle is 0
     */
    public CoaxialSwerveDrivetrain(double trackWidth, double wheelBase, double maxSpeed, PIDFCoefficients swervoPIDFCoefficients, MotorEx[] motors, CRServoEx[] swervos) {;
        if (motors.length != 4 || swervos.length != 4) {
            throw new IllegalArgumentException("Hardware lists for swerve modules must have exactly 4 objects each");
        }
        if (trackWidth <= 0 || wheelBase <= 0 || maxSpeed <= 0) {
            throw new IllegalArgumentException("trackWidth, wheelBase, and maxSpeed must have positive values");
        }

        this.trackWidth = trackWidth;
        this.wheelBase = wheelBase;
        this.maxSpeed = maxSpeed;
        this.maxAngularSpeed = maxSpeed / Math.hypot(trackWidth / 2, wheelBase / 2);

        for (Motor motor : motors) {
            motor.setRunMode(Motor.RunMode.RawPower);
            motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        }

        this.modules[0] = new CoaxialSwerveModule(motors[0], swervos[0], new Vector2d(trackWidth / 2, wheelBase / 2), maxSpeed, swervoPIDFCoefficients);
        this.modules[1] = new CoaxialSwerveModule(motors[1], swervos[1], new Vector2d(-trackWidth / 2, wheelBase / 2), maxSpeed, swervoPIDFCoefficients);
        this.modules[2] = new CoaxialSwerveModule(motors[2], swervos[2], new Vector2d(-trackWidth / 2, -wheelBase / 2), maxSpeed, swervoPIDFCoefficients);
        this.modules[3] = new CoaxialSwerveModule(motors[3], swervos[3], new Vector2d(trackWidth / 2, -wheelBase / 2), maxSpeed, swervoPIDFCoefficients);
    }

    /**
     * Sets the hardware minimum caching tolerance/difference between writes
     * and the requested new power before it is actually written to the hardware
     * @param motorCachingTolerance the caching tolerance for motors
     * @param swervoCachingTolerance the caching tolerance for servos
     * @return this object for chaining purposes
     */
    public CoaxialSwerveDrivetrain setCachingTolerance(double motorCachingTolerance, double swervoCachingTolerance) {
        for (CoaxialSwerveModule module : modules) {
            module.setCachingTolerance(motorCachingTolerance, swervoCachingTolerance);
        }
        return this;
    }

    /**
     * Sets the target velocity the drivetrain should move at (robot-centric), while also limited by {@link #setMaxSpeed(double)}
     * @param targetVelocity the target velocity the drivetrain should move at (robot-centric)
     */
    public void setTargetVelocity(ChassisSpeeds targetVelocity) {
        double maxScaleOverOutput = 1;
        double maxAllowedLinearSpeed = maxSpeed * maxOutput;
        double maxAllowedAngularSpeed = maxAngularSpeed * maxOutput;
        if (Math.abs(targetVelocity.vxMetersPerSecond / maxAllowedLinearSpeed) > maxScaleOverOutput) {
            maxScaleOverOutput = Math.abs(targetVelocity.vxMetersPerSecond / maxAllowedLinearSpeed);
        }
        if (Math.abs(targetVelocity.vyMetersPerSecond / maxAllowedLinearSpeed) > maxScaleOverOutput) {
            maxScaleOverOutput = Math.abs(targetVelocity.vyMetersPerSecond / maxAllowedLinearSpeed);
        }
        if (Math.abs(targetVelocity.omegaRadiansPerSecond / maxAllowedAngularSpeed) > maxScaleOverOutput) {
            maxScaleOverOutput = Math.abs(targetVelocity.omegaRadiansPerSecond / maxAllowedAngularSpeed);
        }
        
        this.targetVelocity = new ChassisSpeeds(
                targetVelocity.vxMetersPerSecond / maxScaleOverOutput,
                targetVelocity.vyMetersPerSecond / maxScaleOverOutput,
                targetVelocity.omegaRadiansPerSecond / maxScaleOverOutput
        );
    }

    /**
     * Updates the modules to follow the current target velocity of the drivetrain
     */
    public Vector2d[] update() {
        Vector2d[] moduleVelocities = new Vector2d[modules.length];
        // Copy of the module velocities but with just magnitudes, to be normalized with the normalize method
        double[] moduleVelocitiesMagnitude = new double[moduleVelocities.length];

        // [本專案修正] 官方 0.3.3 原本的寫法有兩個問題：
        //   1. normalize() 只會把「大於 1」的值縮到 1，但這裡的值是速度（in/s 或 m/s），
        //      單位不對，應該先除以 maxSpeed 換成 0~1 的比例再正規化。
        //   2. Vector2d.scale() 會回傳新物件、不會改到原本的向量，原本沒有接回來，
        //      等於完全沒有正規化（平移加旋轉時，輪速可能超過上限，四顆輪子的比例會跑掉）。
        // 原本的程式：
        //   moduleVelocitiesMagnitude[i] = moduleVelocities[i].magnitude();
        //   normalize(moduleVelocitiesMagnitude);
        //   moduleVelocities[i].scale(moduleVelocitiesMagnitude[i] / moduleVelocities[i].magnitude());
        for (int i = 0; i < modules.length; i++) {
            moduleVelocities[i] = modules[i].calculateVectorRobotCentric(targetVelocity);
            moduleVelocitiesMagnitude[i] = moduleVelocities[i].magnitude() / maxSpeed; // 換成 0~1 比例
        }

        normalize(moduleVelocitiesMagnitude);

        for (int i = 0; i < modules.length; i++) {
            // Scale the actual module velocities by the scale the normalization did to the magnitudes
            double magnitude = moduleVelocities[i].magnitude();
            if (magnitude > 1e-9) {
                moduleVelocities[i] = moduleVelocities[i].scale(moduleVelocitiesMagnitude[i] * maxSpeed / magnitude);
            }
            // Update the module itself
            modules[i].updateModuleWithVelocity(moduleVelocities[i]);
        }

        return moduleVelocities;
    }

    /**
     * Updates the modules/drivetrain to follow a target velocity (robot-centric)
     * @param targetVelocity the target velocity for the drivetrain
     */
    public void updateWithTargetVelocity(ChassisSpeeds targetVelocity) {
        setTargetVelocity(targetVelocity);
        update();
    }

    /**
     * Updates the modules/drivetrain to create an X (useful for preventing being pushed on the field)
     */
    public void updateWithXLock() {
        for (int i = 0; i < modules.length; i++) {
            double angle = (-Math.PI / 4) + (Math.PI/2 * i);
            // Update the module itself
            modules[i].updateModuleWithVelocity(
                    new Vector2d(Math.cos(angle), Math.sin(angle)).scale(0.0001)
            );
        }
    }

    @Override
    public void stop() {
        for (CoaxialSwerveModule module : modules) {
            module.stop();
        }
    }

    public CoaxialSwerveModule[] getModules() {
        return modules;
    }

    public ChassisSpeeds getTargetVelocity() {
        return targetVelocity;
    }
}