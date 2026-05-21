package org.firstinspires.ftc.teamcode.opmodes

import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import dev.nextftc.bindings.button
import dev.nextftc.core.components.BindingsComponent
import dev.nextftc.core.components.SubsystemComponent
import dev.nextftc.ftc.NextFTCOpMode
import dev.nextftc.ftc.components.BulkReadComponent
import org.firstinspires.ftc.teamcode.subsystems.Intake

@TeleOp(name = "IntakeTest")
class IntakeTest : NextFTCOpMode() {
    init {
        addComponents(
            BulkReadComponent,
            BindingsComponent,
            SubsystemComponent(Intake)
        )
    }

    override fun onStartButtonPressed() {
        button { gamepad1.circle } whenBecomesTrue(Intake.on)
        button { gamepad1.cross } whenBecomesTrue(Intake.spitOut)
    }
}