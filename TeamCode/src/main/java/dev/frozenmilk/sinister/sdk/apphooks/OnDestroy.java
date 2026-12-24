package dev.frozenmilk.sinister.sdk.apphooks;

import android.content.Context;

/** Stands in for the Sloth class of this name, which the AutoTune library calls. See AutoTuneBoot. */
public interface OnDestroy {
    void onDestroy(Context context);
}
