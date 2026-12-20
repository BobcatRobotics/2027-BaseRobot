package first.robot.mechanisms.vision.apriltag;

import org.wpilib.math.geometry.Pose3d;

/**
 * Represents an AprilTag and its pose relative to the field.
 */
public final class AprilTag {

  /** AprilTag ID. */
  public final int ID;

  /** AprilTag pose on the field. */
  public final Pose3d pose;

  /**
   * Creates an AprilTag.
   *
   * @param id AprilTag ID.
   * @param pose AprilTag field pose.
   */
  public AprilTag(int id, Pose3d pose) {
    if (id <= 0) {
      throw new IllegalArgumentException("AprilTag ID must be positive.");
    }

    if (pose == null) {
      throw new IllegalArgumentException("AprilTag pose cannot be null.");
    }

    this.ID = id;
    this.pose = pose;
  }

  public int getID() {
    return ID;
  }

  public Pose3d getPose() {
    return pose;
  }
}