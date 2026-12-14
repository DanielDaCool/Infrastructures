package frc.robot.RobotPose.Vision.visionConfigs;

import edu.wpi.first.math.MatBuilder;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

/**
 * Config for a {@link frc.robot.RobotPose.Vision.VisionTypes.LimelightTagCamera2d}. Only the
 * offset's height, pitch and yaw are read (besides its x and y position), and they are used in
 * the distance math, so they have to be accurate. Pitch is taken as positive = camera tilted
 * up, the opposite of WPILib's right-hand pitch: an exception to the frame contract in
 * {@link BaseVisionSourceConfig}. Roll is ignored.
 *
 * <p>The offset is given in the WPILib robot frame. The Limelight's frame has pitch positive
 * = up (vs WPILib pitch positive = down), so {@link #sourceFrame()} flips pitch: diag(1, 1, -1)
 * for the rotation part (X, Y, Z) = (roll, pitch, yaw).
 */
public class LimelightTagCamera2dConfig extends BaseVisionSourceConfig {
    public LimelightTagCamera2dConfig(String name, Transform3d offset, Matrix<N3, N1> std) {
        super(name, offset, std);
        visionSourceType = VisionSourceType.Limelight2d;
    }

    /** WPILib pitch down = positive; Limelight pitch up = positive -> flip pitch (Z rotation in WPILib is yaw). */
    @Override
    protected Matrix<N3, N3> sourceFrame() {
        // Rotation order in WPILib Transform3d is roll (X), pitch (Y), yaw (Z).
        // Limelight has pitch sign flipped, so we negate the pitch axis (Y).
        return MatBuilder.fill(Nat.N3(), Nat.N3(),
                1, 0, 0,
                0, -1, 0,
                0, 0, 1);
    }
}
