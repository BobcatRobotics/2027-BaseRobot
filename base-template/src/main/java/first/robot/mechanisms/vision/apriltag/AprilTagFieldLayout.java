package first.robot.mechanisms.vision.apriltag;


import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Represents a field layout containing AprilTags.
 *
 * Tag coordinates use the NWU coordinate system.
 * The default origin is the blue alliance wall,
 * right side of the field.
 */
public class AprilTagFieldLayout {

  /** Supported coordinate origins. */
  public enum OriginPosition {
    kBlueAllianceWallRightSide,
    kRedAllianceWallRightSide
  }

  private final Map<Integer, AprilTag> aprilTags = new HashMap<>();

  private final double fieldLength;
  private final double fieldWidth;

  private Pose3d origin = new Pose3d();

  /**
   * Creates a field layout.
   *
   * @param aprilTags AprilTags on the field.
   * @param fieldLength Field length in meters.
   * @param fieldWidth Field width in meters.
   */
  public AprilTagFieldLayout(
      List<AprilTag> aprilTags,
      double fieldLength,
      double fieldWidth) {

    if (aprilTags == null) {
      throw new IllegalArgumentException("AprilTag list cannot be null.");
    }

    if (fieldLength <= 0 || fieldWidth <= 0) {
      throw new IllegalArgumentException(
          "Field dimensions must be positive.");
    }

    this.fieldLength = fieldLength;
    this.fieldWidth = fieldWidth;

    for (AprilTag tag : aprilTags) {
      if (this.aprilTags.putIfAbsent(tag.ID, tag) != null) {
        throw new IllegalArgumentException(
            "Duplicate AprilTag ID: " + tag.ID);
      }
    }

    setOrigin(OriginPosition.kBlueAllianceWallRightSide);
  }

  /**
   * Returns all AprilTags in this layout.
   *
   * @return List of AprilTags.
   */
  public List<AprilTag> getTags() {
    return new ArrayList<>(aprilTags.values());
  }

  /**
   * Returns the field length.
   *
   * @return Field length in meters.
   */
  public double getFieldLength() {
    return fieldLength;
  }

  /**
   * Returns the field width.
   *
   * @return Field width in meters.
   */
  public double getFieldWidth() {
    return fieldWidth;
  }

  /**
   * Changes the coordinate origin.
   *
   * @param position Desired origin.
   */
  public final void setOrigin(OriginPosition position) {

    switch (position) {
      case kBlueAllianceWallRightSide ->
          setOrigin(new Pose3d());

      case kRedAllianceWallRightSide ->
          setOrigin(
              new Pose3d(
                  new Translation3d(
                      fieldLength,
                      fieldWidth,
                      0.0),
                  new Rotation3d(0.0, 0.0, Math.PI)));
    }
  }

  /**
   * Sets a custom coordinate origin.
   *
   * @param origin New coordinate origin.
   */
  public final void setOrigin(Pose3d origin) {
    if (origin == null) {
      throw new IllegalArgumentException("Origin cannot be null.");
    }

    this.origin = origin;
  }

  /**
   * Returns the current coordinate origin.
   *
   * @return Current origin.
   */
  public Pose3d getOrigin() {
    return origin;
  }

  /**
   * Gets the pose of an AprilTag.
   *
   * @param id AprilTag ID.
   * @return Optional containing the tag pose.
   */
  public Optional<Pose3d> getTagPose(int id) {

    AprilTag tag = aprilTags.get(id);

    if (tag == null) {
      return Optional.empty();
    }

    return Optional.of(tag.pose.relativeTo(origin));
  }

  /**
   * Checks whether a tag exists.
   *
   * @param id AprilTag ID.
   * @return True if the tag exists.
   */
  public boolean hasTag(int id) {
    return aprilTags.containsKey(id);
  }
}