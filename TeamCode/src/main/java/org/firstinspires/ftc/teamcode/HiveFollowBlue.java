package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.hive.Alliance;

@TeleOp(name = "Hive Follow BLUE", group = "TeleOp")
public final class HiveFollowBlue extends HiveFollowBase {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
