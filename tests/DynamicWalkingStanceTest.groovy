import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

class StanceLeg extends DHParameterKinematics {
    final TransformNR root
    final double floor
    double[] joints = [0d, 0d, 0d] as double[]
    final List<TransformNR> commands = []

    StanceLeg(String name, double x, double y, double z) {
        super()
        setScriptingName(name)
        root = new TransformNR(x, y, z)
        floor = z
    }

    @Override TransformNR getRobotToFiducialTransform() { root.copy() }
    @Override double[] getCurrentJointSpaceVector() { joints.clone() as double[] }
    @Override TransformNR forwardKinematics(double[] values) { new TransformNR(values[0], values[1], values[2]) }
    @Override double[] inverseKinematics(TransformNR pose) { [pose.getX(), pose.getY(), pose.getZ()] as double[] }
    @Override TransformNR forwardOffset(TransformNR pose) { root.times(pose) }
    @Override TransformNR inverseOffset(TransformNR pose) { root.inverse().times(pose) }
    @Override TransformNR getCurrentTaskSpaceTransform() { forwardOffset(forwardKinematics(joints)) }
    @Override TransformNR getCurrentPoseTarget() { getCurrentTaskSpaceTransform() }
    @Override boolean checkTaskSpaceTransform(TransformNR pose) {
        Math.abs(pose.getX() - root.getX()) <= 50d && Math.abs(pose.getY() - root.getY()) <= 50d &&
            pose.getZ() >= floor - 1e-8 && pose.getZ() <= floor + 5d + 1e-8
    }
    @Override double[] setDesiredTaskSpaceTransform(TransformNR pose, double seconds) {
        assert checkTaskSpaceTransform(pose): "Unreachable command for ${scriptingName}: ${pose}"
        commands.add(pose.copy())
        joints = inverseKinematics(inverseOffset(pose))
        getCurrentJointSpaceVector()
    }
}

// Run with the application's runtime classpath; optionally pass the gait script;
def production = new File(args.length ? args[0] : 'Bowler/DynamicWalking.groovy')
def gaitClass = new GroovyShell(getClass().classLoader).parse(production).getClass()
def fixture = { List<Double> heights, boolean customHeight ->
    def base = new MobileBase()
    def xy = [[30d,20d], [30d,-20d], [-30d,20d], [-30d,-20d]]
    heights.eachWithIndex { z, i -> base.legs.add(new StanceLeg("leg${i}", xy[i][0], xy[i][1], z)) }
    Closure home = { DHParameterKinematics leg ->
        def pose = leg.forwardOffset(new TransformNR())
        if (!customHeight) pose.setZ(pose.getZ() + 25d)
        pose
    }
    def parameters = [5d, 200L, 5d, home, true, 1000L, 2, -20d, 10d, 1d, false, 20d, 15d, 2000L]
    if (customHeight) parameters.add({ DHParameterKinematics leg -> home(leg).getZ() })
    def script = gaitClass.newInstance()
    script.binding = new Binding([args: parameters])
    def engine = script.run()
    engine.source = base
    engine.cachedNewPose = new TransformNR(.4d, 0d, 0d)
    engine.cachedSeconds = .002d
    engine.initializeWalking()
    [base:base, engine:engine]
}

def exercise = { f ->
    def engine = f.engine
    assert engine.newPose.getX() > 0d: 'Forward input must survive stance feasibility checks'
    assert engine.newPosePossible(new TransformNR()): 'Neutral stance and lifted stance must be reachable'
    assert engine.newPosePossible(engine.newPose)
    for (int cycle = 0; cycle < 6; cycle++) {
        def before = f.base.legs.collectEntries { leg -> [(leg):leg.commands.size()] }
        engine.cachedNewPose = new TransformNR(.4d, 0d, 0d)
        engine.cachedSeconds = .002d
        for (double phase : [0d, .125d, .26d, .375d, .51d, .625d, .76d, .875d, 1.01d]) {
            engine.timeOfCycleStart = System.currentTimeMillis() - (long)(phase * engine.stepCycleTime)
            engine.walkingCycle()
        }
        f.base.legs.each { leg ->
            def commands = leg.commands.drop(before[leg])
            assert commands.size() > 1: 'Every leg must keep receiving commands each cycle'
            assert commands.collect { [it.getX(), it.getY()] }.unique().size() > 1: 'Held input must keep advancing each cycle'
        }
    }
    f.base.legs.each { StanceLeg leg ->
        assert leg.commands.any { Math.abs(it.getX() - leg.root.getX()) > .01d }: 'Held input must keep moving feet'
        assert leg.commands.any { it.getZ() > leg.floor + 4.9d }: 'Every leg must lift'
        assert leg.commands.any { Math.abs(it.getZ() - leg.floor) < 1e-8 }: 'Every leg must land at its own starting height'
        assert engine.check(leg, leg.root.copy()): 'Stance and step-over must use the same height source'
        def start = leg.commands.size()
        engine.StepHome(leg)
        assert leg.commands.size() == start + 2
        assert Math.abs(leg.commands[-2].getZ() - leg.floor - 5d) < 1e-8
        assert Math.abs(leg.commands[-1].getZ() - leg.floor) < 1e-8
    }
}

exercise(fixture([-66d,-69d,-70d,-70.91036260090291d], true))
println 'PASS distinct per-leg starting heights through lift, travel, landing and step-home'
exercise(fixture([35d,38d,41d,44d], true))
println 'PASS translated positive starting heights'
exercise(fixture([5d,5d,5d,5d], false))
println 'PASS existing fourteen-argument configured ground plane'
println 'All stance regression cases passed'
System.exit(0)
