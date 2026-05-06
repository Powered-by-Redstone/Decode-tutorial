package org.firstinspires.ftc.teamcode.subsystems

import dev.nextftc.core.subsystems.Subsystem
import dev.nextftc.hardware.impl.MotorEx
import dev.nextftc.hardware.powerable.SetPower
import kotlin.time.Duration.Companion.seconds

object Intake : Subsystem {
    val motor = MotorEx("intake").floatMode()

    val on = SetPower(motor, 1.0)
        .named("intake_on")
        .requires(this)

    val off = SetPower(motor, 0.0)
        .named("intake_off")
        .requires(this)

    val spitOut = SetPower(motor, -1.0)
        .thenWait(0.5.seconds)
        .then(off)
        .named("intake_spitOut")
        .requires(this)



}