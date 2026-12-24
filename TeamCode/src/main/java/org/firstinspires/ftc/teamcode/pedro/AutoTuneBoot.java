package org.firstinspires.ftc.teamcode.pedro;

import android.content.Context;
import android.util.Log;

import com.pedropathing.tuning.autotune.TunerRegistrar;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;

import java.lang.reflect.Field;

/**
 * Starts the AutoTune page without Sloth, so OnBot Java programs still load normally.
 * Sloth found the @Tuner methods and called the private hooks in the library's Hooks class. This class does both.
 * Add each new tuner in register().
 *
 * There is deliberately no @OnDestroy hook: the SDK also destroys the permission-validator activity right
 * after startup, and stopping the server there closed it immediately after it had started. The process
 * exit is enough to release the ports.
 */
public class AutoTuneBoot {
    private static void register() {
        TunerRegistrar.deregisterAll();
        TunerRegistrar.register("Mecanum Tuner", Tuning.mecanumTuner());
        TunerRegistrar.register("Pinpoint Tuner", Tuning.pinpointTuner());
        TunerRegistrar.register("Foresight Tuner", Tuning.foresightTuner());

        TunerRegistrar.register("tests", Tuning.tests());
    }

    private static Object hook(String name) throws ReflectiveOperationException {
        Field field = Class.forName("com.pedropathing.tuning.autotune.Hooks").getDeclaredField(name);
        field.setAccessible(true);
        return field.get(null);
    }

    @OnCreateEventLoop
    public static void start(Context context, FtcEventLoop eventLoop) {
        try {
            register();
            ((dev.frozenmilk.sinister.sdk.apphooks.OnCreateEventLoop) hook("onCreateEventLoop"))
                    .onCreateEventLoop(context, eventLoop);
            Log.i("AutoTuneBoot", "AutoTune server on port 10158, 3 tuners registered");
        } catch (ReflectiveOperationException | RuntimeException e) {
            Log.e("AutoTuneBoot", "AutoTune start failed", e);
            throw new RuntimeException(e);
        }
    }
}
