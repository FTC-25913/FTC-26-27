package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class Vision {
    private static final int TARGET_ID = 20;        // change to your tag ID
    private static final double KP = 0.015;
    private static final double MIN_TURN = 0.05;
    private static final double MAX_TURN = 0.35;
    private static final double TOLERANCE_DEG = 1.0;

    private final Limelight3A limelight;

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    /** Turn power that faces the tag. Returns 0 if aimed or the tag isn't seen. */
    public double getAimTurn() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return 0;

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() != TARGET_ID) continue;

            double tx = tag.getTargetXDegrees();
            if (Math.abs(tx) <= TOLERANCE_DEG) return 0;
            return Range.clip(tx * KP + Math.signum(tx) * MIN_TURN, -MAX_TURN, MAX_TURN);
        }
        return 0;
    }

    public void stop() {
        limelight.stop();
    }
}