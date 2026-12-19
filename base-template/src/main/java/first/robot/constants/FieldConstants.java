package first.robot.constants;

import java.util.Optional;

import org.wpilib.math.geometry.Pose3d;

public class FieldConstants {
    public double fieldLength = 0.0;
    public double fieldWidth = 0.0;
    public double getFieldLength(){
        return fieldLength;
    }   
    public double getFieldWidth(){
        return fieldWidth;
    }   
    public Optional<Pose3d>  getTagPose(int id){
        return Optional.of(new Pose3d());
    }
}
