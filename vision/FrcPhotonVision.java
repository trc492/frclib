/*
 * Copyright (c) 2023 Titan Robotics Club (http://www.titanrobotics.com)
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

package frclib.vision;

import org.apache.commons.math3.geometry.euclidean.threed.Vector3D;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

import frclib.drivebase.FrcSwerveDrive;
import frclib.robotcore.FrcField;
import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVision;
import trclib.vision.TrcVisionPerformanceMetrics;

/**
 * This class implements vision detection using PhotonLib extending PhotonCamera.
 */
public class FrcPhotonVision extends PhotonCamera implements FrcSwerveDrive.VisionMeasurementSource
{
    /**
     * This class encapsulates info of a detected target. It extends TrcVision.TargetInfo so the target can be used by
     * trclib vision consumers (e.g. TrcVisionLocalizer). Poses are in the TRC robot frame (X forward, Y left, angle
     * CCW positive), in inches and degrees.
     */
    public class TargetInfo extends TrcVision.TargetInfo
    {
        public final PhotonPipelineResult result;
        public final PhotonTrackedTarget target;
        public final double timestamp;
        private final Point[] corners = new Point[4];

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param result specifies the latest detection result object.
         * @param target specifies the photon detected target.
         * @param robotToCamera specifies the Transform3d of the camera position on the robot.
         * @param robotPose specifies the estimated robot field pose, null if not available.
         */
        public TargetInfo(
            PhotonPipelineResult result, PhotonTrackedTarget target, Transform3d robotToCamera, TrcPose2d robotPose)
        {
            super(target.getFiducialId() >= 0? Integer.toString(target.getFiducialId()): "Object",
                  FrcPhotonVision.this.cameraInfo, null);
            this.result = result;
            this.target = target;
            this.timestamp = result.getTimestampSeconds();
            this.targetPose2d = FrcPhotonVision.this.getTargetPose(
                target, target.getBestCameraToTarget(), robotToCamera);
            this.robotPose = robotPose;
            for (int i = 0; i < corners.length; i++)
            {
                corners[i] = new Point(target.minAreaRectCorners.get(i).x, target.minAreaRectCorners.get(i).y);
            }
            double side1 = TrcUtil.magnitude(corners[1].x - corners[0].x, corners[1].y - corners[0].y);
            double side2 = TrcUtil.magnitude(corners[2].x - corners[1].x, corners[2].y - corners[1].y);
            if (side2 > side1)
            {
                pixelWidth = side1;
                pixelHeight = side2;
                rotatedRectAngle =
                    Math.toDegrees(Math.atan((corners[1].y - corners[0].y)/(corners[1].x - corners[0].x)));
            }
            else
            {
                pixelWidth = side2;
                pixelHeight = side1;
                rotatedRectAngle =
                    Math.toDegrees(Math.atan((corners[2].y - corners[1].y)/(corners[2].x - corners[1].x)));
            }
            pixelRect = getDetectedRect(corners);
            normalizedTargetArea = target.getArea()/100.0;
            targetDistance = targetPose2d != null? TrcUtil.magnitude(targetPose2d.x, targetPose2d.y): null;
        }   //TargetInfo

        /**
         * This method returns the string form of the detected target.
         *
         * @return string form of the detected target.
         */
        @Override
        public String toString()
        {
            return super.toString() + String.format(Locale.US, ", timestamp=%.6f, target=%s", timestamp, target);
        }   //toString

        /**
         * This method adds a transform to the detected target and returns the result 2D pose projected on the ground.
         *
         * @param target specifies the photon detected target object.
         * @param robotToCam specifies the Transform3d of the camera position on the robot.
         * @param transform specifies the transform to be added to the detected target.
         * @return 2D pose of the new target projected on the ground.
         */
        public TrcPose2d addTransformToTarget(
            PhotonTrackedTarget target, Transform3d robotToCam, Transform3d transform)
        {
            return FrcPhotonVision.this.getTargetPose(
                target, target.getBestCameraToTarget().plus(transform), robotToCam);
        }   //addTransformToTarget

        /**
         * This method calculates the rectangle of the detected AprilTag.
         *
         * @param corners specifies the corners of the MinAreaRect.
         * @return AprilTag rectangle.
         */
        public static Rect getDetectedRect(Point[] corners)
        {
            Rect rect = null;

            if (corners != null &&
                corners[0] != null && corners[1] != null && corners[2] != null && corners[3] != null)
            {
                double xMin = Math.min(corners[0].x, corners[3].x);
                double xMax = Math.max(corners[1].x, corners[2].x);
                double yMin = Math.min(corners[2].y, corners[3].y);
                double yMax = Math.max(corners[0].y, corners[1].y);
                rect = new Rect((int)xMin, (int)yMin, (int)(xMax - xMin), (int)(yMax - yMin));
            }

            return rect;
        }   //getDetectedRect

        //
        // Implements TrcVision.TargetInfo abstract methods.
        //

        /**
         * This method returns the estimated robot field pose from this detection.
         *
         * @return robot field pose, null if not available.
         */
        @Override
        public TrcPose2d getRobotPose()
        {
            return robotPose != null? robotPose.clone(): null;
        }   //getRobotPose

        /**
         * This method returns the 2D pose on the ground of the detected target relative to the camera, in robot
         * axes. The angle is the target's own orientation for a 3D (AprilTag) detection, 0 for a 2D detection.
         *
         * @return target pose relative to the camera, null if not available.
         */
        @Override
        public TrcPose2d getTargetPose()
        {
            return targetPose2d != null? targetPose2d.clone(): null;
        }   //getTargetPose

        /**
         * This method returns the target's ground distance from the camera.
         *
         * @return target ground distance in inches, null if not available.
         */
        @Override
        public Double getTargetDistance()
        {
            return targetDistance;
        }   //getTargetDistance

        /**
         * This method returns the target's real world width.
         *
         * @return null, not supported.
         */
        @Override
        public Double getTargetWidth()
        {
            return null;
        }   //getTargetWidth

        /**
         * This method returns the normalized area of the detected target.
         *
         * @return normalized area of the detected target (0.0 to 1.0).
         */
        @Override
        public Double getNormalizedTargetArea()
        {
            return normalizedTargetArea;
        }   //getNormalizedTargetArea

        /**
         * This method returns the pixel rect of the detected target, calculated from the MinAreaRect corners.
         *
         * @return pixel rect of the detected target.
         */
        @Override
        public Rect getPixelRect()
        {
            return pixelRect;
        }   //getPixelRect

        /**
         * This method returns the pixel width of the detected target (the shorter side of the rotated rect).
         *
         * @return target pixel width.
         */
        @Override
        public Double getPixelWidth()
        {
            return pixelWidth;
        }   //getPixelWidth

        /**
         * This method returns the pixel height of the detected target (the longer side of the rotated rect).
         *
         * @return target pixel height.
         */
        @Override
        public Double getPixelHeight()
        {
            return pixelHeight;
        }   //getPixelHeight

        /**
         * This method returns the target's rotated rectangle angle.
         *
         * @return rotated rectangle angle in degrees.
         */
        @Override
        public Double getRotatedRectAngle()
        {
            return rotatedRectAngle;
        }   //getRotatedRectAngle

        /**
         * This method returns the rotated rect vertices of the detected target.
         *
         * @return rotated rect vertices.
         */
        @Override
        public Point[] getRotatedRectVertices()
        {
            return corners;
        }   //getRotatedRectVertices

        /**
         * This method returns the age of the frame of this detection, on the clock that PhotonLib timestamps use.
         *
         * @return frame age in seconds.
         */
        @Override
        public double getFrameAge()
        {
            return Timer.getTimestamp() - timestamp;
        }   //getFrameAge

    }   //class TargetInfo

    /**
     * This class encapsulates all info necessary for vision to determine the robot estimated pose.
     */
    public static class RobotEstimatedInfo
    {
        public PhotonPipelineResult pipelineResult;
        public MultiTargetPNPResult multiTagResult;
        public Transform3d estimatedTransform;

        public RobotEstimatedInfo(
            PhotonPipelineResult pipelineResult, MultiTargetPNPResult multiTagResult, Transform3d estimatedTransform)
        {
            this.pipelineResult = pipelineResult;
            this.multiTagResult = multiTagResult;
            this.estimatedTransform = estimatedTransform;
        }   //RobotEstimatedInfo

        @Override
        public String toString()
        {
            return "robotEstimatedPose=" +
                   projectTo2d(estimatedTransform.getTranslation(), estimatedTransform.getRotation());
        }   //toString
    }   //class RobotEstimatedInfo

    /**
     * This interface provides the method for Vision to call to get the current camera location. This is only
     * necessary if the camera is mounted on a movable mechanism such as a turret. Whenever vision needs to
     * compute something that requires the exact camera location on the robot, such as getRobotEstimatedPose,
     * it will call the CameraLocation interface. If not provided, it will just use the fixed camera location
     * passed in from CamInfo.
     */
    public interface CameraLocation
    {
        /**
         * This method returns the robot to camera Transform3d at the given time. A camera frame is processed some
         * time after it was taken, so the camera may have moved since.
         *
         * @param timestamp specifies the time the camera frame was taken in seconds.
         * @return robot to camera transform3d.
         */
        Transform3d getRobotToCamera(double timestamp);
    }   //interface CameraLocation

    protected final TrcDbgTrace tracer;
    protected final String instanceName;
    private final TrcVision.CameraInfo cameraInfo;
    private final TrcVision.TargetGroundOffset targetGroundOffset;
    private final CameraLocation cameraLocation;
    protected final Transform3d robotToCamera;
    private TrcVisionPerformanceMetrics performanceMetrics = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param camInfo specifies the camera info.
     * @param targetGroundOffset specifies the method to call to get the target ground offset, used by the 2D model.
     * @param cameraLocation specifies the method to call to get the robot to camera transform. This is useful if
     *        the camera is not mounted fixed on the robot but on a turret, for example. We will call this method
     *        so that it will dynamically determine the robotToCamera transform. This can be null if the camera
     *        is mounted fixed in which case the robotToCamera will be determined by camInfo.
     */
    public FrcPhotonVision(
        TrcVision.CameraInfo camInfo, TrcVision.TargetGroundOffset targetGroundOffset, CameraLocation cameraLocation)
    {
        super(camInfo.camName);
        this.tracer = new TrcDbgTrace();
        this.instanceName = camInfo.camName;
        this.cameraInfo = camInfo;
        this.targetGroundOffset = targetGroundOffset;
        this.cameraLocation = cameraLocation;
        // The TRC robot frame and TrcPose3d angles match WPILib's: only inches/degrees to meters/radians.
        this.robotToCamera = new Transform3d(
            new Translation3d(UnitConversions.inchesToMeters(camInfo.camPose.x),
                              UnitConversions.inchesToMeters(camInfo.camPose.y),
                              UnitConversions.inchesToMeters(camInfo.camPose.z)),
            new Rotation3d(UnitConversions.degreesToRadians(camInfo.camPose.roll),
                           UnitConversions.degreesToRadians(camInfo.camPose.pitch),
                           UnitConversions.degreesToRadians(camInfo.camPose.yaw)));
    }   //FrcPhotonVision

    /**
     * This method returns the photon camera name.
     *
     * @return photon camera name.
     */
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    /**
     * This method returns the robot to camera Transform3d at the given time.
     *
     * @param timestamp specifies the time the camera frame was taken in seconds.
     * @return robot to camera transform3d.
     */
    public Transform3d getRobotToCamera(double timestamp)
    {
        return cameraLocation != null? cameraLocation.getRobotToCamera(timestamp): robotToCamera;
    }   //getRobotToCamera

    /**
     * This method enables/disables performance metrics.
     *
     * @param enabled specifies true to enable performance metrics, false to disable.
     */
    public void setPerformanceMetricsEnabled(boolean enabled)
    {
        if (performanceMetrics == null && enabled)
        {
            performanceMetrics = new TrcVisionPerformanceMetrics(instanceName);
        }
        else if (performanceMetrics != null && !enabled)
        {
            performanceMetrics = null;
        }
    }   //setPerformanceMetricsEnabled

    /**
     * This method prints the performance metrics to the trace log.
     */
    public void printPerformanceMetrics()
    {
        if (performanceMetrics != null)
        {
            performanceMetrics.printMetrics(tracer);
        }
    }   //printPerformanceMetrics

    /**
     * This method projects a given tanslation and rotation transform a TrcPose2d on the ground.
     *
     * @param translation specifies the translation in 3D.
     * @param rotation specifies the rotation in 3D.
     * @return projected pose on the ground.
     */
    public static TrcPose2d projectTo2d(Translation3d translation, Rotation3d rotation)
    {
        Translation2d translation2d = translation.toTranslation2d();
        Rotation2d rotation2d = rotation.toRotation2d();
        return new TrcPose2d(
            UnitConversions.metersToInches(translation2d.getX()),
            UnitConversions.metersToInches(translation2d.getY()),
            rotation2d.getDegrees());
    }   //projectTo2d

    /**
     * This method projects a Pose3d to a TrcPose2d on the ground.
     *
     * @param pose specifies the pose in 3D.
     * @return projected pose on the ground.
     */
    public static TrcPose2d projectPose3dTo2d(Pose3d pose3d)
    {
        return projectTo2d(pose3d.getTranslation(), pose3d.getRotation());
    }   //projectPose3dTo2d

    // /**
    //  * This method returns the 2D field location of the AprilTag with its given ID.
    //  *
    //  * @param aprilTagId sepcifies the AprilTag ID to retrieve its field location.
    //  * @return 2D location of the AprilTag.
    //  */
    // public static TrcPose2d getAprilTagFieldPose(int aprilTagId)
    // {
    //     TrcPose2d aprilTagFieldPose = projectPose3dTo2d(getAprilTagFieldPose3d(aprilTagId, null));
    //     aprilTagFieldPose.angle += 180.0;
    //     aprilTagFieldPose.angle %= 360.0;
    //     return aprilTagFieldPose;
    // }   //getAprilTagFieldPose

    /**
     * This method calculates the target pose of the detected object. If PhotonVision 3D model is enabled
     * (transform3d.translation3d is not zero), it will use the 3D info to calculate the detected object pose
     * projected on the ground. Otherwise, it will use the 2D model (yaw and pitch angles).
     *
     * @param target specifies the Photon detected target.
     * @param camToTarget specifies the Transform3d of the target position from the camera.
     * @param robotToCam specifies the Transform3d of the camera position on the robot.
     * @return target pose from the camera.
     */
    private TrcPose2d getTargetPose(PhotonTrackedTarget target, Transform3d camToTarget, Transform3d robotToCam)
    {
        TrcPose2d targetPose = null;

        if (camToTarget.getX() != 0.0 || camToTarget.getY() != 0.0 || camToTarget.getZ() != 0.0)
        {
            // Transform3d robotToTarget = robotToCam.plus(camToTarget);
            // targetPose = projectTo2d(robotToTarget.getTranslation(), robotToTarget.getRotation());
            // Use PhotonVision 3D model.
            Transform3d translatedCamTransform = new Transform3d(
                new Translation3d(0, 0, 0), robotToCam.getRotation());
            Transform3d projectedCamToTarget = translatedCamTransform.plus(camToTarget);
            Translation2d camToTargetTranslation = projectedCamToTarget.getTranslation().toTranslation2d();
            // Rotation2d camToTargetRotation = projectedCamToTarget.getRotation().toRotation2d();
            var tagXAxisBlock = projectedCamToTarget.getRotation().toMatrix().transpose().block(3, 1, 0, 0);
            Vector3D tagXAxis = new Vector3D(tagXAxisBlock.get(0, 0), tagXAxisBlock.get(1, 0), 0);
            tagXAxis = tagXAxis.normalize().negate();
            // tracer.traceInfo(instanceName, tagXAxis.toString());
            Vector3D robotForward = new Vector3D(1, 0, 0);
            double angle = Math.atan2(
                Vector3D.crossProduct(tagXAxis, robotForward).getNorm(),
                Vector3D.dotProduct(tagXAxis, robotForward));
            angle *= Math.signum(tagXAxis.dotProduct(new Vector3D(0, 1, 0)));
            double deltaX = UnitConversions.metersToInches(camToTargetTranslation.getX());
            double deltaY = UnitConversions.metersToInches(camToTargetTranslation.getY());
            targetPose = new TrcPose2d(deltaX, deltaY, -UnitConversions.radiansToDegrees(angle));
        }
        else
        {
            // Use PhotonVision 2D model.
            double camPitchRadians = -robotToCam.getRotation().getY();
            double targetPitchRadians = UnitConversions.degreesToRadians(target.getPitch());
            // PhotonVision yaw is positive to the right (clockwise).
            double targetBearingRadians = -UnitConversions.degreesToRadians(target.getYaw());
            double targetDistanceInches =
                (targetGroundOffset.getOffset(target) - UnitConversions.metersToInches(robotToCam.getZ())) /
                Math.tan(camPitchRadians + targetPitchRadians);
            // The 2D model gives no target orientation.
            targetPose = new TrcPose2d(
                targetDistanceInches * Math.cos(targetBearingRadians),
                targetDistanceInches * Math.sin(targetBearingRadians),
                0.0);
        }

        return targetPose;
    }   //getTargetPose

    /**
     * This method returns all the targets detected in the latest frame.
     *
     * @param comparator specifies the comparator to sort the targets, null to keep PhotonVision's order (the
     *        pipeline's target sort setting).
     * @return detected targets, null if none.
     */
    public ArrayList<TargetInfo> getDetectedTargets(Comparator<? super TargetInfo> comparator)
    {
        ArrayList<TargetInfo> detectedTargets = null;
        double startTime = TrcTimer.getCurrentTime();
        List<PhotonPipelineResult> results = getAllUnreadResults();

        if (performanceMetrics != null) performanceMetrics.logProcessingTime(startTime);
        if (!results.isEmpty())
        {
            // The list is time sorted with the most recent entry at the end.
            PhotonPipelineResult result = results.get(results.size() - 1);

            if (result.hasTargets())
            {
                Transform3d robotToCam = getRobotToCamera(result.getTimestampSeconds());

                detectedTargets = new ArrayList<>();
                for (PhotonTrackedTarget target: result.getTargets())
                {
                    detectedTargets.add(
                        new TargetInfo(result, target, robotToCam, getRobotEstimatedPose(target, robotToCam)));
                }

                if (comparator != null && detectedTargets.size() > 1)
                {
                    detectedTargets.sort(comparator);
                }

                for (int i = 0; i < detectedTargets.size(); i++)
                {
                    tracer.traceDebug(instanceName, "[%d] DetectedTarget=%s", i, detectedTargets.get(i));
                }
            }
        }

        return detectedTargets;
    }   //getDetectedTargets

    /**
     * This method returns the best target detected in the latest frame: the first one after sorting.
     *
     * @param comparator specifies the comparator to sort the targets, null to keep PhotonVision's order (the
     *        pipeline's target sort setting).
     * @return best detected target, null if none.
     */
    public TargetInfo getBestDetectedTarget(Comparator<? super TargetInfo> comparator)
    {
        ArrayList<TargetInfo> detectedTargets = getDetectedTargets(comparator);
        return detectedTargets != null? detectedTargets.get(0): null;
    }   //getBestDetectedTarget

    /**
     * This method returns the detected AprilTags matching the given IDs, from the most recent unread frame that has
     * any of them.
     *
     * @param comparator specifies the comparator to sort the AprilTags, null to keep PhotonVision's order.
     * @param aprilTagIds specifies the AprilTag IDs to look for, none (or null) for any AprilTag.
     * @return detected AprilTags, null if none.
     */
    public ArrayList<TargetInfo> getDetectedAprilTags(Comparator<? super TargetInfo> comparator, int... aprilTagIds)
    {
        ArrayList<TargetInfo> detectedAprilTags = null;
        double startTime = TrcTimer.getCurrentTime();
        List<PhotonPipelineResult> results = getAllUnreadResults();

        if (performanceMetrics != null) performanceMetrics.logProcessingTime(startTime);
        for (int i = results.size() - 1; detectedAprilTags == null && i >= 0; i--)
        {
            PhotonPipelineResult result = results.get(i);

            if (result.hasTargets())
            {
                double timestamp = result.getTimestampSeconds();
                List<PhotonTrackedTarget> targets = result.getTargets();
                ArrayList<TargetInfo> matchedTags = new ArrayList<>();
                Transform3d robotToCam = getRobotToCamera(timestamp);

                tracer.traceDebug(
                    instanceName, "[%d]: timestamp=%.6f, latency=%.6f, numTargets=%d",
                    i, timestamp, Timer.getTimestamp() - timestamp, targets.size());
                for (PhotonTrackedTarget target: targets)
                {
                    int targetId = target.getFiducialId();
                    // Add the target if its ID matches or no AprilTag IDs are given.
                    if (aprilTagIds == null || aprilTagIds.length == 0 || matchAprilTagId(targetId, aprilTagIds) != -1)
                    {
                        matchedTags.add(
                            new TargetInfo(
                                result, target, robotToCam, getRobotEstimatedPose(target, robotToCam)));
                    }
                }

                if (!matchedTags.isEmpty())
                {
                    if (comparator != null && matchedTags.size() > 1)
                    {
                        matchedTags.sort(comparator);
                    }
                    detectedAprilTags = matchedTags;
                    tracer.traceDebug(instanceName, "DetectedAprilTags=%s", detectedAprilTags);
                }
            }
        }

        return detectedAprilTags;
    }   //getDetectedAprilTags

    /**
     * This method returns the best detected AprilTag matching the given IDs: the first one after sorting.
     *
     * @param comparator specifies the comparator to sort the AprilTags, null to keep PhotonVision's order.
     * @param aprilTagIds specifies the AprilTag IDs to look for, none (or null) for any AprilTag.
     * @return best detected AprilTag, null if none.
     */
    public TargetInfo getBestDetectedAprilTag(Comparator<? super TargetInfo> comparator, int... aprilTagIds)
    {
        ArrayList<TargetInfo> detectedAprilTags = getDetectedAprilTags(comparator, aprilTagIds);
        return detectedAprilTags != null? detectedAprilTags.get(0): null;
    }   //getBestDetectedAprilTag

    /**
     * This method finds a matching AprilTag ID in the specified array and returns the found index.
     *
     * @param id specifies the AprilTag ID to be matched.
     * @param aprilTagIds specifies the AprilTag ID array to find the given ID.
     * @return index in the array that matched the ID, -1 if not found.
     */
    private int matchAprilTagId(int id, int[] aprilTagIds)
    {
        int matchedIndex = -1;

        for (int i = 0; i < aprilTagIds.length; i++)
        {
            if (id == aprilTagIds[i])
            {
                matchedIndex = i;
                break;
            }
        }

        return matchedIndex;
    }   //matchAprilTagId

    /**
     * This method uses the PhotonVision Pose Estimator to get an estimated absolute field position of the robot.
     *
     * @param target specifies the detected target object.
     * @param robotToCamera specifies the Transform3d position of the camera from the robot center.
     * @return absolute robot field position, can be null if not provided.
     */
    public TrcPose2d getRobotEstimatedPose(PhotonTrackedTarget target, Transform3d robotToCamera)
    {
        TrcPose2d robotPose = null;
        Pose3d aprilTagPose3d = FrcField.getAprilTagFieldPose3d(target.fiducialId);

        if (aprilTagPose3d != null)
        {
            Pose3d robotPose3d = PhotonUtils.estimateFieldToRobotAprilTag(
                target.getBestCameraToTarget(), aprilTagPose3d, robotToCamera.inverse());
            Transform2d fieldToRobot2d = new Transform2d(
                robotPose3d.getTranslation().toTranslation2d(), robotPose3d.getRotation().toRotation2d());
            robotPose = new TrcPose2d(
                UnitConversions.metersToInches(fieldToRobot2d.getX()),
                UnitConversions.metersToInches(fieldToRobot2d.getY()),
                fieldToRobot2d.getRotation().getDegrees());
            tracer.traceDebug(instanceName, "EstimatedRobotPose[%d]=%s", target.fiducialId, robotPose);
        }
        else
        {
            tracer.traceDebug(instanceName, "EstimatedRobotPose: failed to get AprilTagPose[%d]", target.fiducialId);
        }

        return robotPose;
    }   //getRobotEstimatedPose

    /**
     * This method uses the PhotonVision MultiTag Pose Estimator to get an estimated field transform of the robot.
     *
     * @return robot estimated info, can be null if not provided.
     */
    public RobotEstimatedInfo getRobotEstimatedInfo()
    {
        RobotEstimatedInfo robotEstimatedInfo = null;
        double startTime = TrcTimer.getCurrentTime();
        List<PhotonPipelineResult> results;
        try
        {
            results = getAllUnreadResults();
        }
        catch (Exception e)
        {
            String msg = e.getMessage();
            tracer.traceErr(
                instanceName, "[time=%.6f] PhotonVision.getAllUnreadResults threw an exception.\n%s",
                Timer.getTimestamp(), msg);
            TrcDbgTrace.printExceptionStack(e);
            // FrcRobot.delayCrash(3.0, msg);
            return null;
        }
        if (performanceMetrics != null) performanceMetrics.logProcessingTime(startTime);

        if (!results.isEmpty())
        {
            // The list is time sorted with the most recent entry at the end.
            PhotonPipelineResult result = results.get(results.size() - 1);
            Optional<MultiTargetPNPResult> multiTagResultOptional = result.getMultiTagResult();
            MultiTargetPNPResult multiTagResult =
                multiTagResultOptional.isPresent()? multiTagResultOptional.get(): null;

            if (multiTagResult != null)
            {
                Transform3d robotToCam = getRobotToCamera(result.getTimestampSeconds());

                robotEstimatedInfo = new RobotEstimatedInfo(
                    result, multiTagResult, multiTagResult.estimatedPose.best.plus(robotToCam.inverse()));
                tracer.traceDebug(
                    instanceName, "MultiTagIDs=%s, robotEstimatedInfo=%s",
                    multiTagResult.fiducialIDsUsed, robotEstimatedInfo);
            }
        }

        return robotEstimatedInfo;
    }   //getRobotEstimatedInfo

    /**
     * This method uses the PhotonVision MultiTag Pose Estimator to get an estimated absolute field position of
     * the robot.
     *
     * @return absolute robot field position, can be null if not provided.
     */
    public TrcPose2d getRobotEstimatedPose()
    {
        RobotEstimatedInfo robotEstimatedInfo = getRobotEstimatedInfo();
        return robotEstimatedInfo != null?
            projectTo2d(robotEstimatedInfo.estimatedTransform.getTranslation(),
                        robotEstimatedInfo.estimatedTransform.getRotation()): null;
    }   //getRobotEstimatedPose

    /**
     * This method calculates the robot's field position by subtracting the AprilTag's field position by the AprilTag
     * position from the camera and the camera position on the robot.
     *
     * @param aprilTagFieldPose3d specifies the AprilTag's field position.
     * @param cameraToTarget specifies the AprilTag's position from the camera.
     * @param robotToCamera specifies the camera's position on the robot.
     * @return robot's field position.
     */
    public TrcPose2d getRobotPoseFromAprilTagFieldPose(
        Pose3d aprilTagFieldPose3d, Transform3d cameraToTarget, Transform3d robotToCamera)
    {
        Pose2d robotPose2d =
            aprilTagFieldPose3d.transformBy(cameraToTarget.inverse()).transformBy(robotToCamera.inverse()).toPose2d();

        return new TrcPose2d(
            UnitConversions.metersToInches(robotPose2d.getX()), UnitConversions.metersToInches(robotPose2d.getY()),
            robotPose2d.getRotation().getDegrees());
    }   //getRobotPoseFromAprilTagFieldPose

    /**
     * This method calculates the target pose with an offset from the given AprilTag pose.
     *
     * @param aprilTagFieldPose3d specifies the AprilTag 3D field pose.
     * @param xOffset specifies the x-offset from AprilTag in inches.
     * @param yOffset specifies the y-offset from AprilTag in inches.
     * @param angleOffset specifies the angle offset in degrees.
     * @return calculated target pose.
     */
    public TrcPose2d getTargetPoseOffsetFromAprilTag(
        Pose3d aprilTagFieldPose3d, double xOffset, double yOffset, double angleOffset)
    {
        // TODO: Need to be debugged.
        Transform2d offset = new Transform2d(
            new Translation2d(UnitConversions.inchesToMeters(xOffset), UnitConversions.inchesToMeters(yOffset)),
            new Rotation2d(UnitConversions.degreesToRadians(angleOffset)));
        Pose2d targetPose2d = aprilTagFieldPose3d.toPose2d().transformBy(offset);
        return new TrcPose2d(
            UnitConversions.metersToInches(targetPose2d.getX()), UnitConversions.metersToInches(targetPose2d.getY()),
            targetPose2d.getRotation().getDegrees() - 180.0);
    }   //getTargetPoseOffsetFromAprilTag

    //
    // Implements FrcSwerveDrive.VisionMeasurementSource interface.
    //

    /**
     * This method returns the robot pose measured from the AprilTags in the latest unread frame.
     *
     * @return vision measurement, null if there is no new frame or its robot pose is not available.
     */
    @Override
    public FrcSwerveDrive.VisionMeasurement getVisionMeasurement()
    {
        RobotEstimatedInfo info = getRobotEstimatedInfo();
        if (info == null) return null;

        List<PhotonTrackedTarget> targets = info.pipelineResult.getTargets();
        if (targets.isEmpty()) return null;

        double totalDistance = 0.0;
        for (PhotonTrackedTarget target: targets)
        {
            totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
        }

        PhotonTrackedTarget bestTarget = info.pipelineResult.getBestTarget();
        return new FrcSwerveDrive.VisionMeasurement(
            new Pose2d(
                info.estimatedTransform.getTranslation().toTranslation2d(),
                info.estimatedTransform.getRotation().toRotation2d()),
            info.pipelineResult.getTimestampSeconds(),
            info.multiTagResult != null? info.multiTagResult.fiducialIDsUsed.size(): 1,
            bestTarget != null? bestTarget.getPoseAmbiguity(): 1.0,
            totalDistance/targets.size());
    }   //getVisionMeasurement

}   //class FrcPhotonVision
