package frc.sim.world.ode;

import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import org.ode4j.math.DQuaternion;
import org.ode4j.math.DVector3;

public class OdeConversions {

    public static DVector3 translationToVector(Translation3d translation) {
        return new DVector3(translation.getX(), translation.getY(), translation.getZ());
    }

    public static DQuaternion rotationToQuaternion(Rotation3d rotation3d) {
        Quaternion quaternion = rotation3d.getQuaternion();
        return new DQuaternion(quaternion.getW(), quaternion.getX(), quaternion.getY(), quaternion.getZ());
    }
}
