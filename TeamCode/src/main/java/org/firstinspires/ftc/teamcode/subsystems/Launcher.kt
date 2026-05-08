package org.firstinspires.ftc.teamcode.subsystems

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
//
    val reset : runnable = runnable {
        flywheelController.reset()
    }
    .named("flywheelController.reset()_RUNNABLE")
    .requires(this)

    val off = (SetPower(motor, 0.0))
    .named("flywheel_off")
    .requires(this)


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

            } else {
                flywheelController.goal = KineticState(velocity = powerAndAngle().first)
                servo.position = powerAndAngle().second
            }

            motor.power = -flywheelController.calculate(KineticState(0.0, encoderVel*60/tpr))
        } else {
            flywheelController.reset()
            motor.power = 0.0
        }

    }

}