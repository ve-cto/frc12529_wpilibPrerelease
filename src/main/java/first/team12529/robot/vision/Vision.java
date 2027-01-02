package first.team12529.robot.vision;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class Vision extends VisionIO {
    
    public Vision(EstimateConsumer estimateConsumer) {
        super(estimateConsumer);

        Matrix<N3, N1> singleTagStdDevs = VecBuilder.fill(4, 4, 8);
        Matrix<N3, N1> multiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
        
        registerCamera("CameraAlpha", new Transform3d(), singleTagStdDevs, multiTagStdDevs);
        registerCamera("CameraBeta", new Transform3d(new Translation3d(), new Rotation3d(new Rotation2d(Degrees.of(90)))), singleTagStdDevs, multiTagStdDevs);
    }
}
