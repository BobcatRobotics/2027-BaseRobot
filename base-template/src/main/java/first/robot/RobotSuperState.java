package first.robot;

import org.wpilib.math.geometry.Pose2d;

public class RobotSuperState {
    private static RobotSuperState instance;
    public Pose2d robotPose = new Pose2d();
    public double vx = 0.0;
    public double vy = 0.0;

    public static RobotSuperState getInstance() {
        if (instance == null) {
            instance = new RobotSuperState();
        }
        return instance;
    }
}
