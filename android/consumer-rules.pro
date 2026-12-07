# Keep JNI native entry points and loader hooks under R8 minification
-keep class com.traverse.riderecording.NativeLoader { *; }
-keepclasseswithmembernames,includedescriptorclasses class com.traverse.riderecording.** {
    native <methods>;
}
