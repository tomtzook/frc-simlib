package frc.sim.world.ode;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.Units;
import frc.sim.world.Body;
import frc.sim.world.BodyBuilder;
import frc.sim.world.shapes.Box;
import frc.sim.world.shapes.Cylinder;
import frc.sim.world.shapes.Shape;
import frc.sim.world.shapes.Sphere;
import org.ode4j.ode.DBody;
import org.ode4j.ode.DGeom;
import org.ode4j.ode.DMass;
import org.ode4j.ode.DSpace;
import org.ode4j.ode.OdeHelper;

import java.util.ArrayList;
import java.util.List;

public class OdeBodyBuilder implements BodyBuilder {

    private final OdeWorld world;
    private final DBody body;
    private final DSpace space;
    private final DMass mass;
    private final List<Shape> composingShapes;

    private String name;
    private Translation3d position;
    private Rotation3d rotation;

    public OdeBodyBuilder(OdeWorld world, DBody body, DSpace space) {
        this.world = world;
        this.body = body;
        this.space = space;
        this.mass = OdeHelper.createMass();
        this.composingShapes = new ArrayList<>();

        name = null;
        position = new Translation3d();
        rotation = new Rotation3d();
    }

    @Override
    public BodyBuilder setName(String name) {
        this.name = name;
        return this;
    }

    @Override
    public BodyBuilder setPosition(Translation3d position) {
        this.position = position;
        return this;
    }

    @Override
    public BodyBuilder setRotation(Rotation3d rotation) {
        this.rotation = rotation;
        return this;
    }

    @Override
    public BodyBuilder addBox(Box box) {
        double lengthXMeters = box.getLengthX().in(Units.Meters);
        double lengthYMeters = box.getLengthY().in(Units.Meters);
        double lengthZMeters = box.getLengthZ().in(Units.Meters);

        DGeom geom = OdeHelper.createBox(space, lengthXMeters, lengthYMeters, lengthZMeters);
        geom.setData(box);
        geom.setBody(body);

        updateOffset(box, geom);

        DMass mass = OdeHelper.createMass();
        mass.setBox(1, lengthXMeters, lengthYMeters, lengthZMeters); // todo: density param with units
        this.mass.add(mass);

        composingShapes.add(box); // todo: make immutable

        return this;
    }

    @Override
    public BodyBuilder addSphere(Sphere sphere) {
        double radiusMeters = sphere.getRadius().in(Units.Meters);

        DGeom geom = OdeHelper.createSphere(space, radiusMeters);
        geom.setData(sphere);
        geom.setBody(body);

        updateOffset(sphere, geom);

        DMass mass = OdeHelper.createMass();
        mass.setSphere(1, radiusMeters); // todo: density param with units
        this.mass.add(mass);

        composingShapes.add(sphere); // todo: make immutable

        return this;
    }

    @Override
    public BodyBuilder addCylinder(Cylinder cylinder) {
        double radiusMeters = cylinder.getRadius().in(Units.Meters);
        double lengthMeters = cylinder.getLength().in(Units.Meters);

        DGeom geom = OdeHelper.createCapsule(space, radiusMeters, lengthMeters);
        geom.setData(cylinder);
        geom.setBody(body);

        updateOffset(cylinder, geom);

        DMass mass = OdeHelper.createMass();
        mass.setCapsule(1, 1, radiusMeters, lengthMeters); // todo: density param with units and direction
        this.mass.add(mass);

        return this;
    }

    @Override
    public Body build() {
        body.setMass(mass);

        OdeBody odeBody = new OdeBody(body, name, composingShapes);
        body.setData(odeBody);

        odeBody.setPosition(position);
        odeBody.setRotation(rotation);

        world.addBody(odeBody);

        return odeBody;
    }

    private void updateOffset(Shape shape, DGeom geom) {
        Transform3d offset = shape.getPosition();
        geom.setOffsetPosition(OdeConversions.translationToVector(offset.getTranslation()));
        geom.setOffsetQuaternion(OdeConversions.rotationToQuaternion(offset.getRotation()));
    }
}
