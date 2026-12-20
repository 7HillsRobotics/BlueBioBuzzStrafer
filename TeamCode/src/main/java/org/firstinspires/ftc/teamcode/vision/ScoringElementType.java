package org.firstinspires.ftc.teamcode.vision;

/** BioBuzz game elements and their measured nominal diameters. */
public enum ScoringElementType {
    UNKNOWN(0.0),
    NECTAR(3.6),
    POLLEN(2.8);

    /** Diameter in inches supplied from the team's game-element measurements. */
    public final double diameterInches;

    ScoringElementType(double diameterInches) {
        this.diameterInches = diameterInches;
    }
}
