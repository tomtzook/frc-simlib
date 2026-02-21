package frc.sim.world.ode;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Force;
import frc.sim.world.Body;
import frc.sim.world.CollisionEvent;
import frc.sim.world.CollisionHandler;
import frc.sim.world.World;
import frc.sim.world.shapes.Shape;
import org.ode4j.math.DMatrix3;
import org.ode4j.math.DMatrix3C;
import org.ode4j.math.DQuaternion;
import org.ode4j.math.DVector3C;
import org.ode4j.ode.DBody;
import org.ode4j.ode.OdeMath;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public class OdeBody implements Body {

    private final DBody body;
    private final String name;
    private final List<Shape> composingShapes;
    private final List<CollisionHandler> collisionHandlers;

    public OdeBody(DBody body, String name, List<Shape> composingShapes) {
        this.body = body;
        this.name = name;
        this.composingShapes = composingShapes;
        collisionHandlers = new ArrayList<>();
    }

    @Override
    public String getName() {
        return name;
    }

    public List<Shape> getComposingShapes() {
        return Collections.unmodifiableList(composingShapes);
    }

    @Override
    public void listenForCollisions(CollisionHandler handler) {
        collisionHandlers.add(handler);
    }

    @Override
    public Translation3d getPosition() {
        DVector3C position = body.getPosition();
        return new Translation3d(position.get0(), position.get1(), position.get2());
    }

    @Override
    public void setPosition(Translation3d translation) {
        body.setPosition(translation.getX(), translation.getY(), translation.getZ());
    }

    @Override
    public Rotation3d getRotation() {
        DMatrix3C rotation = body.getRotation();
        return new Rotation3d(rotation.get00(), rotation.get11(), rotation.get22());
    }

    @Override
    public void setRotation(Rotation3d rotation) {
        DQuaternion quaternion = OdeConversions.rotationToQuaternion(rotation);

        DMatrix3 rotationMat = new DMatrix3();
        OdeMath.dRfromQ(rotationMat, quaternion);
        body.setRotation(rotationMat);
    }

    @Override
    public Pose3d getPose() {
        return new Pose3d(getPosition(), getRotation());
    }

    @Override
    public void setPose(Pose3d pose) {
        setPosition(pose.getTranslation());
        setRotation(pose.getRotation());
    }

    @Override
    public void applyForce(Force magnitude) {

    }

    @Override
    public Body copyTo(World newWorld) {
        return null;
    }

    @Override
    public void remove() {

    }

    void onCollision(CollisionEvent event) {
        for (CollisionHandler handler : collisionHandlers) {
            handler.onCollision(event);
        }
    }
}
