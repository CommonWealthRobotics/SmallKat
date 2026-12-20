import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import com.neuronrobotics.sdk.common.DeviceManager
import com.neuronrobotics.sdk.addons.kinematics.imu.IMUUpdate
import com.neuronrobotics.sdk.addons.kinematics.imu.IMUUpdateListener
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.RotationNR
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

// Run from the SmallKat root; optionally pass the production script path.
class TestLeg extends DHParameterKinematics {
    TransformNR root = new TransformNR()
    double[] joints = [0d, 0d, 5d] as double[]
    final List<TransformNR> commands = []
    final CountDownLatch commanded = new CountDownLatch(1)
    TransformNR targetPose
    @Override TransformNR getCurrentPoseTarget() { targetPose ?: getCurrentTaskSpaceTransform() }

    TestLeg(String name, double x, double y) {
        super()
        setScriptingName(name)
        root = new TransformNR(x, y, 0d, new RotationNR())
    }

    @Override TransformNR getRobotToFiducialTransform() { root.copy() }
    @Override double[] getCurrentJointSpaceVector() { joints.clone() as double[] }
    @Override TransformNR forwardKinematics(double[] values) {
        assert values != null && values.length == 3
        new TransformNR(values[0], values[1], values[2], new RotationNR())
    }
    @Override double[] inverseKinematics(TransformNR pose) {
        [pose.getX(), pose.getY(), pose.getZ()] as double[]
    }
    @Override TransformNR forwardOffset(TransformNR pose) { root.times(pose) }
    @Override TransformNR inverseOffset(TransformNR pose) { root.inverse().times(pose) }
    @Override TransformNR getCurrentTaskSpaceTransform() { forwardOffset(forwardKinematics(joints)) }
    @Override boolean checkTaskSpaceTransform(TransformNR pose) { true }
    @Override boolean checkTaskSpaceTransform(TransformNR pose, double seconds) { true }
    @Override double[] setDesiredTaskSpaceTransform(TransformNR pose, double seconds) {
        commands.add(pose.copy())
        commanded.countDown()
        joints = inverseKinematics(inverseOffset(pose))
        getCurrentJointSpaceVector()
    }
}

class TestBase extends MobileBase {
    CountDownLatch posed = new CountDownLatch(1)
    @Override boolean isAvailable() { true }
    @Override void setGlobalToFiducialTransform(TransformNR pose) {
        super.setGlobalToFiducialTransform(pose)
        posed?.countDown()
    }
}

class TestErrors {
    final List<Throwable> errors = []
    void printStackTrace(Throwable error) {
        errors.add(error)
        throw new AssertionError((Object) "Production reported ${error}")
    }
}

File production = new File(args.length ? args[0] : 'Bowler/DynamicWalking.groovy')
assert production.isFile(): "Missing production script: ${production}"
def shell = new GroovyShell(getClass().classLoader)
def productionClass = shell.parse(production).getClass()
def fixtures = []
def fixture = { List<TestLeg> legs, int groupCount = 2 ->
    def errors = new TestErrors()
    Closure home = { DHParameterKinematics leg ->
        def pose = leg.forwardOffset(new TransformNR())
        pose.setZ(5d)
        pose
    }
    def parameters = [5d, 200L, 5d, home, true, 1000L, groupCount,
                      -20d, 10d, 1d, false, 20d, 15d, 2000L]
    def script = productionClass.newInstance()
    script.binding = new Binding([args: parameters, BowlerStudio: errors])
    def engine = script.run()
    // Prevent DriveArc from launching its hardware worker.
    engine.stepResetter = new Thread()
    def base = new TestBase()
    base.getLegs().addAll(legs)
    def f = [engine: engine, base: base, errors: errors]
    fixtures.add(f)
    f
}
def drive = { f ->
    f.engine.DriveArc(f.base, new TransformNR(20d, 0d, 0d, new RotationNR()), 1d)
    assert f.errors.errors.empty
    assert f.engine.stepResetter.state == Thread.State.NEW
}
def assigned = { f -> f.engine.cycleGroups.values().collectMany { it } }
def complete = { f ->
    def actual = assigned(f)
    def expected = f.base.getLegs()
    assert actual.size() == expected.size()
    expected.each { leg -> assert actual.count { it.is(leg) } == 1 }
    assert f.engine.cycleGroups.keySet().every { it >= 0 && it < f.engine.numStepCycleGroups }
}
def seedCycle = { f ->
    // Emulate worker initialization without invoking a thread or changing grouping.
    f.engine.legs = f.base.getLegs()
    f.engine.numlegs = f.base.getLegs().size()
    f.engine.global = new TransformNR()
    f.engine.newPose = new TransformNR(20d, 0d, 0d, new RotationNR())
    f.engine.cachedNewPose = null
    f.base.getLegs().each { f.engine.cycleStartPoint.put(it, it.getCurrentJointSpaceVector()) }
}
def four = { ->
    [new TestLeg('frontLeft', 30d, 20d), new TestLeg('frontRight', 30d, -20d),
     new TestLeg('backLeft', -30d, 20d), new TestLeg('backRight', -30d, -20d)]
}
def groupOf = { f, leg -> f.engine.cycleGroups.find { key, members -> members.any { it.is(leg) } }?.key }
def cases = [:]
cases['empty warm start then two live legs'] = {
    def f = fixture([])
    drive(f)
    f.base.getLegs().addAll([new TestLeg('first', 20d, 20d), new TestLeg('second', -20d, 20d)])
    drive(f)
    complete(f)
    assert f.engine.cycleStartPoint.keySet().containsAll(f.base.getLegs())
}
cases['second live leg added to the same base'] = {
    def f = fixture([new TestLeg('oldleg', 20d, 20d)])
    drive(f)
    seedCycle(f)
    f.base.getLegs().add(new TestLeg('newleg', 30d, 20d))
    drive(f)
    complete(f)
}
cases['same-count identity replacement'] = {
    def f = fixture(four())
    drive(f)
    seedCycle(f)
    def old = f.base.getLegs().set(0, new TestLeg('replacement', 30d, 20d))
    drive(f)
    complete(f)
    assert !f.engine.cycleStartPoint.containsKey(old)
    assert f.engine.cycleStartPoint.containsKey(f.base.getLegs()[0])
}
cases['removal clears all stale references'] = {
    def f = fixture(four())
    drive(f)
    seedCycle(f)
    f.base.getLegs().remove(0)
    drive(f)
    complete(f)
    assert f.engine.cycleStartPoint.keySet() == f.base.getLegs().toSet()
    f.base.getLegs().clear()
    drive(f)
    complete(f)
    assert f.engine.cycleStartPoint.isEmpty()
}
[[0d, 20d], [0d, -20d], [20d, 0d], [-20d, 0d], [0d, 0d]].each { xy ->
    cases["root boundary ${xy}"] = {
        def legs = four()
        legs[0].root = new TransformNR(xy[0], xy[1], 0d, new RotationNR())
        def f = fixture(legs)
        drive(f)
        complete(f)
    }
}
cases['four legs preserve diagonal pairs'] = {
    def legs = four()
    def f = fixture(legs)
    drive(f)
    complete(f)
    assert groupOf(f, legs[0]) == groupOf(f, legs[3])
    assert groupOf(f, legs[1]) == groupOf(f, legs[2])
    assert groupOf(f, legs[0]) != groupOf(f, legs[1])
}
cases['six legs preserve alternating triples'] = {
    def legs = (0..<6).collect { new TestLeg("leg${it}", 20d + it, 20d) }
    def f = fixture(legs)
    drive(f)
    complete(f)
    assert [0, 2, 4].collect { groupOf(f, legs[it]) }.toSet().size() == 1
    assert [1, 3, 5].collect { groupOf(f, legs[it]) }.toSet().size() == 1
    assert groupOf(f, legs[0]) != groupOf(f, legs[1])
}
[1, 2, 3].each { count ->
    cases["configured group count ${count}"] = {
        def f = fixture(four(), count)
        drive(f)
        complete(f)
        assert !f.engine.getUpLegs().empty
    }
}
cases['unchanged structure preserves in-flight cycle'] = {
    def f = fixture(four())
    drive(f)
    seedCycle(f)
    f.engine.timeOfCycleStart = 123456L
    f.engine.stepCycleTime = 876L
    f.engine.stepCycyleActiveIndex = 1
    f.engine.walkingState = f.engine.walkingState.getClass().enumConstants[1]
    def state = f.engine.walkingState
    def starts = new HashMap(f.engine.cycleStartPoint)
    drive(f)
    complete(f)
    assert f.engine.timeOfCycleStart == 123456L
    assert f.engine.stepCycleTime == 876L
    assert f.engine.stepCycyleActiveIndex == 1
    assert f.engine.walkingState == state
    assert f.engine.cycleStartPoint.keySet() == starts.keySet()
    starts.each { leg, vector -> assert f.engine.cycleStartPoint[leg].is(vector) }
}
cases['placement change refreshes diagonal membership'] = {
    def legs = four()
    def f = fixture(legs)
    drive(f)
    seedCycle(f)
    legs[0].root.setY(-20d)
    drive(f)
    complete(f)
    assert groupOf(f, legs[0]) == groupOf(f, legs[1])
    assert groupOf(f, legs[0]) != groupOf(f, legs[3])
}
[1, 2].each { count ->
    cases["walking progresses with ${count} same-quadrant legs"] = {
        def legs = (0..<count).collect { new TestLeg("walker${it}", 20d + it, 20d) }
        def f = fixture(legs)
        drive(f)
        seedCycle(f)
        def e = f.engine
        e.timeOfCycleStart = System.currentTimeMillis() - (long) (e.stepCycleTime * 0.1d)
        e.walkingCycle()
        assert legs.every { !it.commands.empty }
        int completed = 0
        3.times {
            assert !e.getUpLegs().empty: 'Active group must skip empty groups'
            [0.3d, 0.6d, 0.8d, 1.1d].each { fraction ->
                e.timeOfCycleStart = System.currentTimeMillis() - (long) (e.stepCycleTime * fraction)
                long before = e.timeOfCycleStart
                e.walkingCycle()
                if (e.timeOfCycleStart > before) completed++
            }
        }
        assert completed >= 3: 'Repeated cycles must complete rather than freeze'
        assert legs.every { leg ->
            leg.commands.collect { [it.getX(), it.getY(), it.getZ()] }.toSet().size() > 2
        }
    }
}

cases['close joins worker removes only controller and leaves edited pose untouched'] = {
    def leg = new TestLeg('virtualLeg', 20d, 20d)
    def f = fixture([leg])
    f.engine.stepResetter = null
    f.base.setWalkingDriveEngine(f.engine)
    f.engine.DriveArc(f.base, new TransformNR(20d, 0d, 0d, new RotationNR()), 1d)
    Thread worker
    synchronized(f.engine) { worker = f.engine.stepResetter }
    assert leg.commanded.await(5, TimeUnit.SECONDS)
    assert DeviceManager.getSpecificDevice(f.engine.getScriptingName()).is(f.engine)
    f.base.stopDrive()
    assert !worker.alive
    assert !DeviceManager.listConnectedDevice().any { DeviceManager.getSpecificDevice(it).is(f.engine) }
    assert f.base.isAvailable()
    assert f.engine.source == null
    assert f.engine.global == null && f.engine.cachedNewPose == null
    assert f.engine.legs.empty && f.engine.cycleGroups.isEmpty() && f.engine.cycleStartPoint.isEmpty()
    int writes = leg.commands.size()
    f.base.setGlobalToFiducialTransform(new TransformNR(321d, 43d, 12d, new RotationNR()))
    f.engine.close()
    assert leg.commands.size() == writes
    assert f.base.getFiducialToGlobalTransform().getX() == 321d
}
cases['restart samples edited origin replacement legs and desired home instead of feedback'] = {
    def f = fixture([new TestLeg('old', 20d, 20d)])
    drive(f)
    f.engine.close()
    def leg = new TestLeg('replacement', 40d, 30d)
    leg.targetPose = leg.forwardOffset(new TransformNR(7d, 8d, 9d, new RotationNR()))
    f.base.getLegs().clear()
    f.base.getLegs().add(leg)
    f.base.setGlobalToFiducialTransform(new TransformNR(123d, 45d, 6d, new RotationNR()))
    f.base.posed = new CountDownLatch(1)
    f.engine.loopTimingMS = Long.MAX_VALUE
    f.engine.DriveArc(f.base, new TransformNR(20d, 0d, 0d, new RotationNR()), 1d)
    assert f.base.posed.await(5, TimeUnit.SECONDS)
    synchronized(f.engine) {
        assert f.engine.global.getX() == 123d
        assert f.engine.global.getY() == 45d
        assert f.engine.legs == [leg]
        assert f.engine.cycleStartPoint[leg].toList() == [7d, 8d, 9d]
    }
    f.engine.close()
    assert f.base.getFiducialToGlobalTransform().getX() == 123d
}
cases['close preserves foreign IMU listeners and rejects queued owned callbacks'] = {
    def f = fixture([])
    int updates = 0
    IMUUpdateListener foreign = { update -> updates++ } as IMUUpdateListener
    f.base.imu.addhardwareListeners(foreign)
    f.base.imu.addvirtualListeners(foreign)
    drive(f)
    def stale = f.engine.ownedImuListener
    f.engine.close()
    def update = new IMUUpdate(0d, 0d, 0d, 0d, 0d, 0d, 0L)
    stale.onIMUUpdate(update)
    f.base.imu.setHardwareState(update)
    f.base.imu.setVirtualState(update)
    assert updates == 2
    assert f.engine.source == null
    f.engine.stepResetter = new Thread()
    drive(f)
    stale.onIMUUpdate(new IMUUpdate(null, null, null, null, null, null, 0L))
}

def failures = []
cases.each { name, test ->
    try {
        test()
        println "PASS ${name}"
    } catch (Throwable failure) {
        failures.add(name)
        System.err.println("FAIL ${name}: ${failure}")
        failure.printStackTrace(System.err)
    } finally {
        fixtures.each { it.engine.close() }
        fixtures.clear()
    }
}
assert failures.empty: "${failures.size()} of ${cases.size()} regressions failed: ${failures.join(', ')}"
println "All ${cases.size()} DynamicWalking regressions passed"
