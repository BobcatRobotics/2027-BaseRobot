package first.robot.mechanisms.vision;

import java.util.List;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;

import first.robot.mechanisms.vision.apriltag.AprilTag;
import first.robot.mechanisms.vision.apriltag.AprilTagFieldLayout;

public class VisionConstants {
  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      new AprilTagFieldLayout(
          List.of(
              new AprilTag(
                  1,
                  new Pose3d(1.0, 1.0, 1.5, new Rotation3d())),
              new AprilTag(
                  2,
                  new Pose3d(2.0, 1.0, 1.5, new Rotation3d())),
              new AprilTag(
                  3,
                  new Pose3d(3.0, 1.0, 1.5, new Rotation3d()))),
          16.54,
          8.21);


  // Limelight constants are configured here and the name should be accessed from here
  // when constructor for the limelightConstants runs it will upload the offsets to the limelight
  // Camera data, names must match names configured on coprocessor
  // side is right-positive
  public static limelightConstants[] cameraConstants = {
    new limelightConstants("limelight-shooter", 0.423418, 0.0, 0.310388, 0.0, 27, 0.0), 
    //new limelightConstants("limelight-intake", 0.08586724, 0.0, 0.53385466, 0.0, 23, 180),
    new limelightConstants("limelight-intake", -0.434, Units.inchesToMeters(-9.825), Units.inchesToMeters(19.03), 0.0, 26, 180), //update needed
    new limelightConstants("limelight-fleft", 0.26162,-0.313182,0.165608, 0.0, 27, 90),
    new limelightConstants("limelight-fright",  0.26162, 0.313182,0.165608, 0.0, 27, -90)

};

public static List<Integer> IgnoreTags = List.of(28, 29,30,31, 32,23);

  // Robot to camera transforms
  // (Not used by Limelight, configure in web UI instead)
  public static Transform3d robotToCamera0 =
      new Transform3d(0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, 0.0));
  public static Transform3d robotToCamera1 =
      new Transform3d(-0.2, 0.0, 0.2, new Rotation3d(0.0, -0.4, Math.PI));

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;
  
  // Standard deviation baselines, for 1 meter distance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.05; // Meters originally  0.02
  public static double angularStdDevBaseline = 0.01; // Radians originally 0.06

  // Standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0, // Camera 1
        1.0,
        1.0
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // More stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // No rotation data available

  public static double linearStdDevMegatag2Base = 0.1;
  public static double angularStdDevMegatag2Base = Double.POSITIVE_INFINITY;
}