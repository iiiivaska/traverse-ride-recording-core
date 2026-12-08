plugins {
    kotlin("jvm") version "2.1.20"
}

group = "com.traverse.sdk"
version = "0.2.1-SNAPSHOT"

val unifiedNative: Boolean = providers.gradleProperty("traverse.unifiedNative")
    .map { it.equals("true", ignoreCase = true) }
    .orElse(false)
    .get()

// When unifiedNative == true (monorepo Gradle includeBuild), standalone externalNativeBuild
// is disabled so apps/native-core produces one libtraverse_native_core.so without duplicates.
val resolvedNativeLibraryName: String =
    if (unifiedNative) "traverse_native_core" else "traverse_ride_recording_core"

sourceSets {
    main {
        kotlin.srcDir("android/src/main/kotlin")
    }
}

tasks.register("printNativeLoaderConfig") {
    doLast {
        println("ride-recording-core unifiedNative=$unifiedNative lib=$resolvedNativeLibraryName")
    }
}
