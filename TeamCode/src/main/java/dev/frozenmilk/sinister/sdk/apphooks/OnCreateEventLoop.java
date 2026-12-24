package dev.frozenmilk.sinister.sdk.apphooks;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;

/** Stands in for the Sloth class of this name, which the AutoTune library calls. See AutoTuneBoot. */
public interface OnCreateEventLoop {
    void onCreateEventLoop(Context context, FtcEventLoop eventLoop);
}
