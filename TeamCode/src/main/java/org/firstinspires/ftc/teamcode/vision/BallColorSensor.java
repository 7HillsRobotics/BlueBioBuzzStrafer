package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

/** Reads the shooter-entry color sensor and latches the last identified element briefly. */
@Config
public final class BallColorSensor {
    public static class Params {
        /** Enable after adding a NormalizedColorSensor and matching this Robot Configuration name. */
        public boolean enabled = false;
        /** Set to the sensor's exact name in the FTC Robot Configuration. */
        public String sensorName = "ballColor";
        /** Normalized alpha threshold; tune with no ball present, then with each ball at the sensor. */
        public float presenceAlphaThreshold = 0.12f;
        /** Ignore dim or nearly gray readings; tune after setting the sensor LED and mounting distance. */
        public float minimumSaturation = 0.22f;
        /** Yellow hue limits in degrees; yellow identifies the 2.8-inch Pollen. */
        public float pollenHueMinimumDegrees = 35.0f;
        public float pollenHueMaximumDegrees = 75.0f;
        /** Keep the classification through sensor dropouts while the ball settles into the shooter. */
        public long detectedTypeHoldMilliseconds = 2500;
    }

    public static Params PARAMS = new Params();

    private final NormalizedColorSensor sensor;
    private ScoringElementType detectedType = ScoringElementType.UNKNOWN;
    private ScoringElementType rawType = ScoringElementType.UNKNOWN;
    private float alpha;
    private float hueDegrees = Float.NaN;
    private float saturation;
    private long lastDetectedTimeMs;

    public BallColorSensor(HardwareMap hardwareMap) {
        sensor = PARAMS.enabled
                ? hardwareMap.get(NormalizedColorSensor.class, PARAMS.sensorName)
                : null;
    }

    /** Call once per robot loop. Yellow is Pollen; red or blue is Nectar. */
    public void update() {
        if (sensor == null) {
            rawType = ScoringElementType.UNKNOWN;
            detectedType = ScoringElementType.UNKNOWN;
            alpha = 0;
            hueDegrees = Float.NaN;
            saturation = 0;
            return;
        }

        NormalizedRGBA colors = sensor.getNormalizedColors();
        alpha = colors.alpha;
        int argb = colors.toColor();
        float[] hsv = new float[3];
        Color.colorToHSV(argb, hsv);
        hueDegrees = hsv[0];
        saturation = hsv[1];
        rawType = classify(alpha, hueDegrees, saturation);

        long now = System.currentTimeMillis();
        if (rawType != ScoringElementType.UNKNOWN) {
            detectedType = rawType;
            lastDetectedTimeMs = now;
        } else if (now - lastDetectedTimeMs > PARAMS.detectedTypeHoldMilliseconds) {
            detectedType = ScoringElementType.UNKNOWN;
        }
    }

    private static ScoringElementType classify(float alpha, float hue, float saturation) {
        if (!Float.isFinite(alpha) || alpha < PARAMS.presenceAlphaThreshold
                || !Float.isFinite(hue) || saturation < PARAMS.minimumSaturation) {
            return ScoringElementType.UNKNOWN;
        }
        if (hue >= PARAMS.pollenHueMinimumDegrees
                && hue <= PARAMS.pollenHueMaximumDegrees) {
            return ScoringElementType.POLLEN;
        }
        // Nectar is alliance colored red or blue. Reject green and other hues so an
        // empty sensor or an unrelated object cannot silently select a Nectar shot.
        if (hue <= 25.0f || hue >= 190.0f && hue <= 270.0f) {
            return ScoringElementType.NECTAR;
        }
        return ScoringElementType.UNKNOWN;
    }

    public ScoringElementType getDetectedType() {
        return detectedType;
    }

    public ScoringElementType getRawType() {
        return rawType;
    }

    public float getAlpha() {
        return alpha;
    }

    public float getHueDegrees() {
        return hueDegrees;
    }

    public float getSaturation() {
        return saturation;
    }

    public boolean isAvailable() {
        return sensor != null;
    }
}
