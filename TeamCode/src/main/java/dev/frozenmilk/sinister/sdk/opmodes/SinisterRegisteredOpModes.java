package dev.frozenmilk.sinister.sdk.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;

import java.lang.reflect.Method;

/**
 * Stands in for the Sloth class of this name. AutoTune uses it to run each tuning step as an OpMode.
 * This version adds the step to the SDK's own OpMode list, so the SDK still loads OnBot Java programs.
 */
public final class SinisterRegisteredOpModes {
    public static final SinisterRegisteredOpModes INSTANCE = new SinisterRegisteredOpModes();

    private SinisterRegisteredOpModes() {
    }

    public void register(OpModeMeta meta, OpMode opMode) {
        RegisteredOpModes.getInstance().register(meta, opMode);
    }

    public void unregister(OpModeMeta meta) {
        try {
            // The SDK method is protected.
            Method method = RegisteredOpModes.class.getDeclaredMethod("unregister", OpModeMeta.class);
            method.setAccessible(true);
            method.invoke(RegisteredOpModes.getInstance(), meta);
        } catch (ReflectiveOperationException e) {
            throw new RuntimeException(e);
        }
    }
}
