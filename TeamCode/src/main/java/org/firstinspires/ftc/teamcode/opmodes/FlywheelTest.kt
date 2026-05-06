package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import dev.nextftc.ftc.NextFTCOpMode
import org.firstinspires.ftc.teamcode.subsystems.Launcher
import dev.nextftc.ftc.components.BulkReadComponent
import dev.nextftc.core.components.BindingsComponent
import dev.nextftc.bindings.button
import dev.nextftc.core.components.SubsystemComponent
import org.firstinspires.ftc.teamcode.subsystems.Launcher.motor

@TeleOp(name = "FlywheelTest")
class FlywheelTest : NextFTCOpMode() {
    init {
        addComponents(
            BulkReadComponent,
            BindingsComponent,
            SubsystemComponent(Launcher)
        )
    }

    override fun onStartButtonPressed() {
        //replace off in square to on
        button { gamepad1.square } whenBecomesTrue(Launcher.off)
        button { gamepad1.triangle } whenBecomesTrue(Launcher.flywheelController.reset())
    }
}
