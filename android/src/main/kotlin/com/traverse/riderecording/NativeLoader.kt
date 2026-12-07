package com.traverse.riderecording

/**
 * Resolves the native shared library name for standalone vs. unified packaging.
 * In unified host builds (`-Ptraverse.unifiedNative=true`), symbols live inside
 * `libtraverse_native_core.so`; in standalone SDK builds they live inside
 * `libtraverse_ride_recording_core.so`.
 */
public object NativeLoader {
    public const val STANDALONE_LIBRARY_NAME: String = "traverse_ride_recording_core"
    public const val UNIFIED_LIBRARY_NAME: String = "traverse_native_core"

    @Volatile
    private var configuredLibraryName: String = STANDALONE_LIBRARY_NAME

    @Volatile
    private var loaded: Boolean = false

    public fun configure(unifiedNative: Boolean) {
        configuredLibraryName = if (unifiedNative) UNIFIED_LIBRARY_NAME else STANDALONE_LIBRARY_NAME
    }

    public fun libraryName(): String = configuredLibraryName

    public fun loadOnce(loader: (String) -> Unit = System::loadLibrary) {
        if (loaded) return
        synchronized(this) {
            if (!loaded) {
                loader(configuredLibraryName)
                loaded = true
            }
        }
    }
}
