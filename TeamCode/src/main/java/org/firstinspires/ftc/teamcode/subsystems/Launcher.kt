package org.firstinspires.ftc.teamcode.subsystems

import com.bylazar.opmodecontrol.ActiveOpMode
import dev.nextftc.control.KineticState
import dev.nextftc.control.builder.controlSystem
import dev.nextftc.control.feedback.PIDCoefficients
import dev.nextftc.control.feedforward.BasicFeedforwardParameters
import dev.nextftc.core.subsystems.Subsystem
import dev.nextftc.hardware.impl.MotorEx
import dev.nextftc.hardware.impl.ServoEx
import dev.nextftc.hardware.powerable.SetPower
import dev.nextftc.core.units.mm
import dev.nextftc.core.units.cm
import dev.nextftc.core.units.Distance
import com.pedropathing.geometry.Pose
import dev.nextftc.core.commands.utility.InstantCommand



operator fun KineticState.div(b:Double): KineticState {
    return KineticState(
        this.position/b,
        this.velocity/b,
        this.acceleration/b
    )
}

object Launcher : Subsystem {
    //motor a servo
    val motor = MotorEx("flywheel").floatMode()
    val servo = ServoEx("launcher")
//
    //PID setup
    var flywheelPIDCoefficients = PIDCoefficients(0.0065,0.0,0.0)
    var flywheelFFParams = BasicFeedforwardParameters(0.000235, 0.0, 0.0)
    val tpr = 8192.0 // tpr = Ticks/Rotation
    // commandy spin up, off, boolean supplier kterej rekne jestli uz je spinned up, kdyz je running tak by mel sam od sebe udrzovat otacky pomoci pid

    val flywheelController = controlSystem {
        velPid(flywheelPIDCoefficients)
        basicFF(flywheelFFParams)
    }

    var run = false
    var manual = true
    var manualGoal = 2500.0
    var manualServoPos = 1.0

    val on = InstantCommand {
        run = true
    }

    val reset = InstantCommand {
        flywheelController.reset()
    }
    .named("flywheelController.reset()_RUNNABLE")
    .requires(this)

    val off = (SetPower(motor, 0.0))
    .named("flywheel_off")
    .requires(this)

//    fun powerAndAngle(currentPos: Pose? = null): Pair<Double, Double> {
//        val goal = if(isBlue) {
//            Pose(2.0,142.0)
//        } else {
//            Pose(142.0,142.0)
//        }
//
//        val dist = if (currentPos == null){
//            follower.pose.distanceFrom(goal).inches
//        } else {
//            currentPos.distanceFrom(goal).inches
//        }
//
//        // distance to (motor power, servo pos)
//        val measurements: List<Pair<Distance, Pair<Double, Double>>> = listOf(
//            3800.mm to (3050.0 to 0.09),
//            3590.mm to (3000.0 to 0.12), //shoot pos far
//            3400.mm to (2850.0 to 0.13),
//            3000.mm to (2650.0 to 0.16),
//            2600.mm to (2500.0 to 0.16),
//            2500.mm to (2400.0 to 0.2),
//            2300.mm to (2300.0 to 0.3),
//            2000.mm to (2200.0 to 0.38),
//            1800.mm to (2100.0 to 0.55),
//            1600.mm to (2100.0 to 0.68),
//            1500.mm to (2000.0 to 0.8),
//            1400.mm to (2950.0 to 1.0)
//        )
//
//        val sorted = measurements.sortedBy { it.first.inCm }
//
//        if (dist <= sorted.first().first) return sorted.first().second
//        if (dist >= sorted.last().first) return sorted.last().second
//
//        val (lower, upper) = sorted
//            .zipWithNext()
//            .first { (a, b) ->
//                dist.cm in a.first.inCm..b.first.inCm
//            }
//
//        val (dist1, p1) = lower
//        val (dist2, p2) = upper
//
//        val (motor1, servo1) = p1
//        val (motor2, servo2) = p2
//
//        val t = (dist - dist1) / (dist2 - dist1)
//
//        return (motor1 + t * (motor2 - motor1)) to (servo1 + t * (servo2 - servo1))
//    }
//
//    override fun initialize() {
//        run = false
//        flywheelController.reset()
//    }
//
    var lastTime = 0.0
    var encoderVel : Double = 0.0
    var lastPos = 0.0

    override fun periodic() {
        val currentTime = dev.nextftc.ftc.ActiveOpMode.runtime
        val currentPos = motor.currentPosition
        encoderVel = (currentPos - lastPos) / (currentTime - lastTime)
        lastTime = currentTime
        lastPos = currentPos


        if(run) {
            if(manual){
                flywheelController.goal = KineticState(velocity = manualGoal)
                servo.position = manualServoPos

            }
//            else {
//                flywheelController.goal = KineticState(velocity = powerAndAngle().first)
//                servo.position = powerAndAngle().second
//            }

            motor.power = -flywheelController.calculate(KineticState(0.0, encoderVel*60/tpr))
        } else {
            flywheelController.reset()
            motor.power = 0.0
        }

    }

}