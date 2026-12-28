/*
 * Copyright (c) 2025 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package frclib.drivebase;

import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveModule;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcDriveBaseOdometry;
import trclib.sensor.TrcGyro;
import trclib.timer.TrcTimer;

/**
 * This class implements a swerve drive base with the WPILib swerve kinematics and odometry. Optionally, it fuses robot
 * poses from vision into the odometry with the WPILib pose estimator (see createPoseEstimator).
 */
public class FrcSwerveDrive extends TrcSwerveDrive implements TrcDriveBaseOdometry
{
    /**
     * This class contains a robot pose measured by vision from AprilTags, and the info for deciding how much to trust
     * it.
     */
    public static class VisionMeasurement
    {
        public final Pose2d robotPose;
        public final double timestamp;
        public final int numTags;
        public final double ambiguity;
        public final double avgTagDistance;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param robotPose specifies the robot field pose at frame time, in meters.
         * @param timestamp specifies the time the frame was captured in seconds, on the clock of the WPILib
         *        Timer.getTimestamp method.
         * @param numTags specifies the number of AprilTags the pose was calculated from.
         * @param ambiguity specifies the pose ambiguity if the pose was calculated from a single AprilTag (0.0 for not
         *        ambiguous to 1.0), not used with multiple AprilTags.
         * @param avgTagDistance specifies the average distance of the AprilTags from the camera in meters.
         */
        public VisionMeasurement(
            Pose2d robotPose, double timestamp, int numTags, double ambiguity, double avgTagDistance)
        {
            this.robotPose = robotPose;
            this.timestamp = timestamp;
            this.numTags = numTags;
            this.ambiguity = ambiguity;
            this.avgTagDistance = avgTagDistance;
        }   //VisionMeasurement

        /**
         * This method returns the string form of the object.
         *
         * @return string form of the object.
         */
        @Override
        public String toString()
        {
            return "(pose=" + robotPose + ", timestamp=" + timestamp + ", numTags=" + numTags +
                   ", ambiguity=" + ambiguity + ", avgTagDistance=" + avgTagDistance + ")";
        }   //toString
    }   //class VisionMeasurement

    /**
     * This interface is implemented by a vision source (e.g. a camera) that measures the robot pose.
     */
    public interface VisionMeasurementSource
    {
        /**
         * This method returns the robot pose measured from the latest frame that has not been returned before.
         *
         * @return vision measurement, null if there is no new one.
         */
        VisionMeasurement getVisionMeasurement();
    }   //interface VisionMeasurementSource

    private static final String moduleName = FrcSwerveDrive.class.getSimpleName();
    private final SwerveDriveKinematics kinematics;
    private final double maxDriveSpeed; // in m/s
    private final double maxTurnSpeed;  // in rad/s
    private final SwerveDriveOdometry odometry;
    // The odometry is updated on the IO thread, vision measurements are added and the pose is set and read on other
    // threads. The WPILib odometry and pose estimator are not thread safe, so this guards them and the poses.
    private final Object poseLock = new Object();
    private Pose2d currentPose = new Pose2d();
    private TrcPose2d trcPose = new TrcPose2d();
    // Robot Estimated Pose fused with Vision.
    private VisionMeasurementSource[] visionSources = null;
    private SwerveDrivePoseEstimator poseEstimator = null;
    private double prevTimestamp = Double.NaN;

    /**
     * Constructor: Creates an instance of the 4-wheel swerve drive base.
     *
     * @param gyro specifies the gyro. If none, it can be set to null.
     * @param wheelBaseWidth specifies the width of the wheel base in inches.
     * @param wheelBaseLength specifies the length of the wheel base in inches.
     * @param maxDriveSpeed specifies the robot's max translational velocity in inches/sec.
     * @param maxTurnSpeed specifies the robot's max rotational velocity in degrees/sec.
     * @param flModule specifies the left front swerve module of the drive base.
     * @param frModule specifies the right front swerve module of the drive base.
     * @param blModule specifies the left back swerve module of the drive base.
     * @param brModule specifies the right back swerve module of the drive base.
     */
    public FrcSwerveDrive(
        TrcGyro gyro, double wheelBaseWidth, double wheelBaseLength, double maxDriveSpeed, double maxTurnSpeed,
        TrcSwerveModule flModule, TrcSwerveModule frModule, TrcSwerveModule blModule, TrcSwerveModule brModule)
    {
        super(gyro, wheelBaseWidth, wheelBaseLength, flModule, frModule, blModule, brModule);
        this.maxDriveSpeed = UnitConversions.inchesToMeters(maxDriveSpeed);
        this.maxTurnSpeed = Math.toRadians(maxTurnSpeed);

        // Define kinematics (order: FL, FR, BL, BR)
        double halfWheelbase = UnitConversions.inchesToMeters(wheelBaseLength / 2.0);
        double halfTrackwidth = UnitConversions.inchesToMeters(wheelBaseWidth / 2.0);
        this.kinematics = new SwerveDriveKinematics(
            new Translation2d(halfWheelbase, halfTrackwidth),
            new Translation2d(halfWheelbase, -halfTrackwidth),
            new Translation2d(-halfWheelbase, halfTrackwidth),
            new Translation2d(-halfWheelbase, -halfTrackwidth));

        // Initial module positions (distance in meters, angle as Rotation2d)
        SwerveModulePosition[] initialPositions = getModulePositions();
        // Init odometry (gyro angle as Rotation2d; convert from TrcLib degrees)
        Rotation2d initialGyro = getGyroRotation();
        this.odometry = new SwerveDriveOdometry(kinematics, initialGyro, initialPositions, currentPose);
        updateCache();
    }   //FrcSwerveDrive

    /**
     * This method creates a robot pose estimator that fuses the robot poses from vision into the odometry. Call
     * visionUpdate periodically to add the vision measurements.
     *
     * @param visionSources specifies one or more vision sources that measure the robot pose. A null entry is skipped
     *        (e.g. a camera that is not used).
     */
    public void createPoseEstimator(VisionMeasurementSource... visionSources)
    {
        if (this.poseEstimator != null)
        {
            throw new IllegalStateException("PoseEstimator has already been created.");
        }

        if (visionSources == null || visionSources.length == 0)
        {
            throw new IllegalArgumentException("Must provide 1 or more vision measurement sources.");
        }

        SwerveDrivePoseEstimator estimator = new SwerveDrivePoseEstimator(
            kinematics, getGyroRotation(), getModulePositions(),
            new Pose2d(),
            // ---- State Std Devs (Odometry Trust) ----
            VecBuilder.fill(
                0.05,   // x meters
                0.05,   // y meters
                Math.toRadians(2.0)  // heading radians
            ),
            // ---- Vision Std Devs (Vision Trust) ----
            VecBuilder.fill(
                0.5,    // x meters
                0.5,    // y meters
                Math.toRadians(10.0)
            )
            // // ---- State Std Devs (Odometry Trust) ----
            // VecBuilder.fill(
            //     0.1,   // x meters
            //     0.1,   // y meters
            //     Math.toRadians(5.0)  // heading radians
            // ),
            // // ---- Vision Std Devs (Vision Trust) ----
            // VecBuilder.fill(
            //     0.5,    // x meters
            //     0.5,    // y meters
            //     Math.toRadians(15.0)
            // )
        );
        synchronized (poseLock)
        {
            this.visionSources = visionSources;
            this.poseEstimator = estimator;
        }
    }   //createPoseEstimator

    /**
     * This method gets the estimated robot pose on the field.
     *
     * @return estimated robot pose.
     */
    public TrcPose2d getEstimatedRobotPose()
    {
        return getPosition();
    }   //getEstimatedRobotPose

    // Enable this only if:
    // - Long range single-tag drift
    // - Slow convergence
    // - Odometry divergence at 3-5 meters.
    private static final boolean compensateForDistance = false;

    /**
     * This method is called periodically to update robot estimated pose from vision. The pose estimator blends each
     * measurement with the odometry, so a pose error is removed gradually over several measurements.
     *
     * @return true if vision update was successful, false if vision does not see AprilTag.
     */
    public boolean visionUpdate()
    {
        return visionUpdate(false);
    }   //visionUpdate

    /**
     * This method is called to update robot estimated pose from vision.
     *
     * @param overwritePose specifies true to set the robot pose to the best vision measurement (most AprilTags, then
     *        the closest) so the whole pose error is removed at once, false to blend all measurements with the
     *        odometry.
     * @return true if vision update was successful, false if vision does not see AprilTag.
     */
    public boolean visionUpdate(boolean overwritePose)
    {
        boolean success = false;
        VisionMeasurement bestMeasurement = null;
        // Pose2d currEstimatedPose = poseEstimator.getEstimatedPosition();

        if (poseEstimator == null)
        {
            throw new IllegalStateException("PoseEstimator has not been created.");
        }

        for (VisionMeasurementSource visionSource: visionSources)
        {
            if (visionSource == null) continue;

            VisionMeasurement measurement = visionSource.getVisionMeasurement();
            if (measurement == null) continue;

            // Reject bad single-tag ambiguity
            if (measurement.numTags == 1 && measurement.ambiguity > 0.3) continue;
            // if (measurement.numTags == 1 && measurement.ambiguity > 0.25) continue;

            // -------------------------------
            // Final covariance model (stable + bounded)
            // -------------------------------
            double xyStdDev;
            double thetaStdDev;
            if (measurement.numTags >= 2)
            {
                // Multi-tag is inherently well constrained
                xyStdDev = 0.05;
                thetaStdDev = UnitConversions.degreesToRadians(1.5);
                // thetaStdDev = UnitConversions.degreesToRadians(10.0);
            }
            else if (compensateForDistance)
            {
                // Single-tag uncertainty increases with distance
                xyStdDev = 0.15 + measurement.avgTagDistance * 0.1;
                // xyStdDev = 0.12 + measurement.avgTagDistance * 0.08;
                thetaStdDev = UnitConversions.degreesToRadians(6.0 + measurement.avgTagDistance * 2.0);
                // thetaStdDev = UnitConversions.degreesToRadians(8.0 + measurement.avgTagDistance * 3.0);
                // Hard safety caps (prevents EKF instability)
                xyStdDev = Math.min(xyStdDev, 0.5);
                thetaStdDev = Math.min(thetaStdDev, UnitConversions.degreesToRadians(25.0));
                // xyStdDev = Math.min(xyStdDev, 0.6);
                // thetaStdDev = Math.min(thetaStdDev, UnitConversions.degreesToRadians(30.0));
            }
            else
            {
                // The following does not adjust for distance, may be more stable.
                xyStdDev = 0.25;
                thetaStdDev = UnitConversions.degreesToRadians(10.0);
                // xyStdDev = 0.3;
                // thetaStdDev = UnitConversions.degreesToRadians(20.0);
            }

            // // === DIAGNOSTIC GATING (loosened for now) ===
            // double distError =
            //     currEstimatedPose.getTranslation().getDistance(measurement.robotPose.getTranslation());
            // double angleErrorDeg =
            //     currEstimatedPose.getRotation().minus(measurement.robotPose.getRotation()).getDegrees();

            // // Loosened thresholds — revert to these if you still see big jumps
            // if (distError > 1.0 || Math.abs(angleErrorDeg) > 30.0)
            // {
            //     tracer.traceDebug(moduleName,
            //         "Vision Gated OUT: distError=%.3fm, angleError=%.1f°, tags=%d, pose=%s",
            //         distError, angleErrorDeg, measurement.numTags, measurement.robotPose);
            //     continue;
            // }

            // // Tighter gate only when moving VERY fast (still present but less aggressive)
            // TrcPose2d robotVel = getVelocity();
            // double speedMps = UnitConversions.inchesToMeters(Math.hypot(robotVel.x, robotVel.y));
            // if (speedMps > 2.0 && (distError > 0.4 || Math.abs(angleErrorDeg) > 12.0))
            // {
            //     tracer.traceDebug(moduleName,
            //         "Vision Gated OUT (fast): speed=%.1fm/s, distError=%.3fm, angleError=%.1f°",
            //         speedMps, distError, angleErrorDeg);
            //     continue;
            // }

            // // If we reach here, the measurement is accepted
            // tracer.traceDebug(moduleName,
            //     "Vision ACCEPTED: distError=%.3fm, angleError=%.1f°, tags=%d, std=(%.3f,%.1f°)",
            //     distError, angleErrorDeg, measurement.numTags, xyStdDev, Math.toDegrees(thetaStdDev));

            double now = Timer.getTimestamp();
            if (Math.abs(measurement.timestamp - now) > 1.5)
            {
                tracer.traceWarn(moduleName,
                    "Bad vision timestamp skipped: vision=%.3f, now=%.3f, delta=%.3f",
                    measurement.timestamp, now, now - measurement.timestamp);
                continue;
            }

            success = true;
            if (overwritePose)
            {
                if (bestMeasurement == null || measurement.numTags > bestMeasurement.numTags ||
                    measurement.numTags == bestMeasurement.numTags &&
                    measurement.avgTagDistance < bestMeasurement.avgTagDistance)
                {
                    bestMeasurement = measurement;
                }
                continue;
            }

            synchronized (poseLock)
            {
                poseEstimator.addVisionMeasurement(
                    measurement.robotPose, measurement.timestamp,
                    VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev));
            }
        }

        if (bestMeasurement != null)
        {
            overwritePose(bestMeasurement.robotPose, bestMeasurement.timestamp);
        }

        return success;
    }   //visionUpdate

    /**
     * This method sets the robot pose to the given vision pose. The vision pose is where the robot was when the frame
     * was taken, so it is advanced by the robot's movement since then.
     *
     * @param visionPose specifies the robot field pose at frame time, in meters.
     * @param timestamp specifies the time the frame was captured in seconds.
     */
    private void overwritePose(Pose2d visionPose, double timestamp)
    {
        synchronized (poseLock)
        {
            TrcPose2d prevPose = trcPose.clone();
            Pose2d robotPose = poseEstimator.getEstimatedPosition();
            Pose2d framePose = poseEstimator.sampleAt(timestamp).orElse(robotPose);

            currentPose = visionPose.plus(robotPose.minus(framePose));
            poseEstimator.resetPose(currentPose);
            trcPose.x = UnitConversions.metersToInches(currentPose.getX());
            trcPose.y = UnitConversions.metersToInches(currentPose.getY());
            trcPose.angle = currentPose.getRotation().getDegrees();
            tracer.traceInfo(moduleName, "Overwrite pose with vision: %s->%s", prevPose, trcPose);
        }
    }   //overwritePose

    /**
     * This method implements holonomic drive where x controls how fast the robot will go in the x direction, and y
     * controls how fast the robot will go in the y direction. Rotation controls how fast the robot rotates and
     * gyroAngle specifies the heading the robot should maintain.
     *
     * @param owner     specifies the ID string of the caller for checking ownership, can be null if caller is not
     *                  ownership aware.
     * @param xPower    specifies the x power.
     * @param yPower    specifies the y power.
     * @param turnPower specifies the rotating power.
     * @param gyroAngle specifies the gyro angle to maintain for field relative drive. DO NOT use this with inverted.
     * @param driveTime specifies the amount of time in seconds after which the drive base will stop.
     * @param event     specifies the event to signal when driveTime has expired, can be null if not provided.
     */
    @Override
    public void holonomicDrive(
        String owner, double xPower, double yPower, double turnPower, Double gyroAngle, double driveTime,
        TrcEvent event)
    {
        tracer.traceDebug(
            moduleName,
            "owner=%s, x=%s, y=%s, turn=%s, gyroAngle=%s, driveTime=%s, event=%s",
            owner, xPower, yPower, turnPower, gyroAngle, driveTime, event);

        if (validateOwnership(owner))
        {
            boolean fieldRelative = gyroAngle != null;

            if (!fieldRelative && isGyroAssistEnabled())
            {
                // Apply assist features (only in robot-relative mode)
                turnPower += getGyroAssistPower(turnPower);
            }

            if (isAntiTippingEnabled())
            {
                xPower += getAntiTippingPower(true);
                yPower += getAntiTippingPower(false);
            }

            xPower = TrcUtil.clipRange(xPower);
            yPower = TrcUtil.clipRange(yPower);
            turnPower = TrcUtil.clipRange(turnPower);

            // Scale powers to velocities in m/s and rad/s
            // TRC robot frame matches WPILib ChassisVelocities: x forward, y left, turn CCW positive.
            ChassisVelocities targetVelocities = new ChassisVelocities(
                xPower * maxDriveSpeed, yPower * maxDriveSpeed, turnPower * maxTurnSpeed);
            if (fieldRelative)
            {
                targetVelocities = targetVelocities.toRobotRelative(Rotation2d.fromDegrees(gyroAngle));
            }
            // Kinematics → module velocities
            double currTimestamp = TrcTimer.getCurrentTime();
            if (!Double.isNaN(prevTimestamp))
            {
                // Cap loop time to 50 msec.
                double dT = Math.min(currTimestamp - prevTimestamp, 0.05);
                // Ignore extreme fast loop to avoid introducing noise.
                if (dT > 1e-4)
                {
                    targetVelocities = targetVelocities.discretize(dT);
                }
            }
            prevTimestamp = currTimestamp;
            SwerveModuleVelocity[] moduleVelocities = kinematics.toSwerveModuleVelocities(targetVelocities);
            for (int i = 0; i < swerveModules.length; i++)
            {
                Rotation2d currentAngle = Rotation2d.fromDegrees(swerveModules[i].getSteerAngle());
                // These methods return the result, they don't change the object.
                moduleVelocities[i] = moduleVelocities[i].optimize(currentAngle);
                // A timed drive is commanded only once: nothing would raise the speed again as the wheels turn.
                if (driveTime == 0.0)
                {
                    moduleVelocities[i] = moduleVelocities[i].cosineScale(currentAngle);
                }
            }
            // Desaturate to prevent exceeding max speed
            moduleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(moduleVelocities, maxDriveSpeed);
            // Send to modules
            for (int i = 0; i < swerveModules.length; i++)
            {
                swerveModules[i].driveMotor.setVelocity(UnitConversions.metersToInches(moduleVelocities[i].velocity));
                swerveModules[i].setSteerAngle(moduleVelocities[i].angle.getDegrees(), false, true);
            }
            // Do Timed Drive if necessary
            setDriveTime(owner, driveTime, event);
        }
    }   //holonomicDrive

    /**
     * This method set all the wheels into an X configuration so that nobody can bump us out of position.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     */
    @Override
    public void setXMode(String owner)
    {
        if (validateOwnership(owner))
        {
            stopDriveMotors();
            swerveModules[MotorIndex.FrontLeft.value].setSteerAngle(45.0);
            swerveModules[MotorIndex.FrontRight.value].setSteerAngle(-45.0);
            swerveModules[MotorIndex.BackLeft.value].setSteerAngle(-45.0);
            swerveModules[MotorIndex.BackRight.value].setSteerAngle(45.0);
        }
    }   //setXMode

    /**
     * This method returns the created kinematics object.
     *
     * @return kinematics object.
     */
    public SwerveDriveKinematics getKinematics()
    {
        return kinematics;
    }   //getKinematics

    /**
     * This method returns the current Gyro rotation.
     *
     * @return current gyro rotation.
     */
    private Rotation2d getGyroRotation()
    {
        return Rotation2d.fromDegrees(gyro != null? gyro.getZHeading().value: 0.0);
    }   //getGyroRotation

    /**
     * This method returns the current swerve modules positions.
     *
     * @return swerve modules positions.
     */
    private SwerveModulePosition[] getModulePositions()
    {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < positions.length; i++)
        {
            double distanceMeters = UnitConversions.inchesToMeters(swerveModules[i].driveMotor.getPosition());
            double steerAngleRad = Math.toRadians(swerveModules[i].getSteerAngle());
            positions[i] = new SwerveModulePosition(distanceMeters, new Rotation2d(steerAngleRad));
        }
        return positions;
    }   //getModulePositions

    //
    // Implements TrcDriveBaseOdometry interface.
    //

    /**
     * This method is called once at the beginning of the INPUT_TASK loop. Odometry device can update their cache
     * at this time.
     */
    @Override
    public void updateCache()
    {
        double gyroYawDeg = gyro != null? gyro.getZHeading().value: 0.0;
        Rotation2d gyroRot = Rotation2d.fromDegrees(gyroYawDeg);
        SwerveModulePosition[] positions = getModulePositions();

        synchronized (poseLock)
        {
            if (poseEstimator != null)
            {
                try
                {
                    currentPose = poseEstimator.update(gyroRot, positions);
                }
                catch (Exception e)
                {
                    tracer.traceErr(
                        moduleName,
                        "PoseEstimator.update() failed, use previous pose this cycle.\nError: " + e.getMessage());
                }
            }
            else
            {
                currentPose = odometry.update(gyroRot, positions);
            }

            trcPose.x = UnitConversions.metersToInches(currentPose.getX());
            trcPose.y = UnitConversions.metersToInches(currentPose.getY());
            trcPose.angle = currentPose.getRotation().getDegrees();
            tracer.traceDebug(moduleName, "Odometry: %s, gyro=%s", trcPose, gyroYawDeg);
        }
    }   //updateCache

    /**
     * This method resets the DriveBase position.
     */
    @Override
    public void reset()
    {
        setPosition(new TrcPose2d(0.0, 0.0, 0.0));
    }   //reset

    /**
     * This method returns the DriveBase position.
     *
     * @return DriveBase position.
     */
    @Override
    public TrcPose2d getPosition()
    {
        synchronized (poseLock)
        {
            return trcPose.clone();
        }
    }   //getPosition

    /**
     * This method sets the DriveBase position.
     *
     * @param pose specifies the DriveBase position.
     */
    @Override
    public void setPosition(TrcPose2d pose)
    {
        Pose2d pose2d = pose.toPose2d();
        SwerveModulePosition[] pos = getModulePositions();
        Rotation2d gyroRot = getGyroRotation();

        synchronized (poseLock)
        {
            odometry.resetPosition(gyroRot, pos, pose2d);
            if (poseEstimator != null)
            {
                poseEstimator.resetPosition(gyroRot, pos, pose2d);
            }
            currentPose = pose2d;
            trcPose = pose.clone();
        }
    }   //setPosition

    /**
     * This method returns the DriveBase velocity.
     *
     * @return DriveBase velocity.
     */
    @Override
    public TrcPose2d getVelocity()
    {
        // Sample current module velocities (drive velocity in m/s and steer angle)
        SwerveModuleVelocity[] currentVelocities = new SwerveModuleVelocity[4];
        for (int i = 0; i < currentVelocities.length; i++)
        {
            TrcSwerveModule module = swerveModules[i];
            currentVelocities[i] = new SwerveModuleVelocity(
                UnitConversions.inchesToMeters(module.driveMotor.getVelocity()),
                Rotation2d.fromDegrees(module.getSteerAngle()));
        }

        ChassisVelocities velocities = kinematics.toChassisVelocities(currentVelocities);

        return new TrcPose2d(
            UnitConversions.metersToInches(velocities.vx), UnitConversions.metersToInches(velocities.vy),
            Math.toDegrees(velocities.omega));
    }   //getVelocity

}   //class FrcSwerveDrive
