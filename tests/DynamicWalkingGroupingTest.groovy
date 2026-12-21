import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

class GroupingLeg extends DHParameterKinematics {
    TransformNR root
    GroupingLeg(String name, double x, double y, double z = 0d) {
        super()
        setScriptingName(name)
        root = new TransformNR(x, y, z)
    }
    @Override TransformNR getRobotToFiducialTransform() { root.copy() }
    @Override double[] getCurrentJointSpaceVector() { [0d] as double[] }
}

def production = new File(args.length ? args[0] : 'Bowler/DynamicWalking.groovy')
def gaitClass = new GroovyShell(getClass().classLoader).parse(production).getClass()
def fixture = { List<GroupingLeg> legs ->
    def base = new MobileBase()
    base.legs.addAll(legs)
    def script = gaitClass.newInstance()
    script.binding = new Binding([args:[5d,200L,5d,{ leg -> leg.root.copy() },true,1000L,2,-20d,10d,1d,false,20d,15d,2000L]])
    def engine = script.run()
    engine.source = base
    engine.buildCycleGroups()
    [base:base, engine:engine]
}
def four = { double x, double y ->
    [new GroupingLeg('frontLeft',x+30d,y+20d), new GroupingLeg('frontRight',x+30d,y-20d),
     new GroupingLeg('backLeft',x-30d,y+20d), new GroupingLeg('backRight',x-30d,y-20d)]
}
def groupOf = { f, leg -> f.engine.cycleGroups.find { group, members -> members.any { it.is(leg) } }.key }
def diagonal = { f, legs ->
    assert groupOf(f,legs[0]) == groupOf(f,legs[3]): 'Front-left and back-right must share a group'
    assert groupOf(f,legs[1]) == groupOf(f,legs[2]): 'Front-right and back-left must share a group'
    assert groupOf(f,legs[0]) != groupOf(f,legs[1]): 'Opposite diagonals must use different groups'
}
def cases = [:]
[[0d,0d], [100d,200d], [-100d,-200d], [100d,-200d]].each { offset ->
    cases["translation ${offset}"] = {
        def legs = four(offset[0],offset[1])
        diagonal(fixture(legs), legs)
    }
}
cases['actual offset and asymmetric robot attachments'] = {
    def legs = [new GroupingLeg('frontLeft',172d,42d,10d), new GroupingLeg('frontRight',172d,-6d,3d),
                new GroupingLeg('backLeft',33d,57d,14d), new GroupingLeg('backRight',30d,-10d,11d)]
    diagonal(fixture(legs),legs)
    diagonal(fixture([legs[2],legs[0],legs[3],legs[1]]),legs)
}
cases['whole-layout translation preserves in-flight cycle'] = {
    def legs = four(0d,0d)
    def f = fixture(legs)
    f.engine.timeOfCycleStart = 123456L
    f.engine.walkingState = f.engine.walkingState.class.enumConstants[1]
    def state = f.engine.walkingState
    def starts = new HashMap(f.engine.cycleStartPoint)
    legs.each { it.root.translateX(200d); it.root.translateY(300d) }
    f.engine.buildCycleGroups()
    diagonal(f,legs)
    assert f.engine.timeOfCycleStart == 123456L
    assert f.engine.walkingState == state
    starts.each { leg, vector -> assert f.engine.cycleStartPoint[leg].is(vector) }
}
cases['all limb attachments contribute to center lines'] = {
    def legs = four(0d,0d)
    def f = fixture(legs)
    def appendage = new GroupingLeg('head',200d,0d)
    f.base.appendages.add(appendage)
    f.engine.buildCycleGroups()
    assert groupOf(f,legs[0]) == groupOf(f,legs[2])
    assert groupOf(f,legs[1]) == groupOf(f,legs[3])
    assert groupOf(f,legs[0]) != groupOf(f,legs[1])
    assert f.engine.cycleGroups.values().flatten().size() == 4
    appendage.root.setX(0d)
    f.engine.buildCycleGroups()
    diagonal(f,legs)
}
cases['center-line equality remains deterministic after translation'] = {
    def legs = [new GroupingLeg('east',1d,0d), new GroupingLeg('west',-1d,0d),
                new GroupingLeg('north',0d,1d), new GroupingLeg('south',0d,-1d)]
    def f = fixture(legs)
    def before = legs.collect { groupOf(f,it) }
    legs.each { it.root.translateX(50d); it.root.translateY(-75d) }
    f.engine.buildCycleGroups()
    assert legs.collect { groupOf(f,it) } == before
}
cases['empty legs and alternating hexapod grouping remain supported'] = {
    def empty = fixture([])
    assert empty.engine.cycleGroups.values().flatten().empty
    def legs = (0..<6).collect { new GroupingLeg("leg${it}",100d+it,200d) }
    def f = fixture(legs)
    assert [0,2,4].collect { groupOf(f,legs[it]) }.unique().size() == 1
    assert [1,3,5].collect { groupOf(f,legs[it]) }.unique().size() == 1
    assert groupOf(f,legs[0]) != groupOf(f,legs[1])
}
def failures = []
cases.each { name, test ->
    try { test(); println "PASS ${name}" }
    catch (Throwable failure) { failures.add(name); System.err.println("FAIL ${name}: ${failure}") }
}
assert failures.empty: "Grouping failures: ${failures}"
println "All ${cases.size()} centroid grouping regressions passed"
