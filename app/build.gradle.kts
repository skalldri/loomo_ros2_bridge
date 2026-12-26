plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.jetbrains.kotlin.android)
}

android {
    namespace = "com.autom8ed.lr2"
    compileSdk = 34
    // Builds libloomo_aec.so (src/main/cpp: the echo canceller); needs meson and ninja on PATH.
    ndkVersion = "27.1.12297006"

    defaultConfig {
        applicationId = "com.autom8ed.lr2"
        minSdk = 22
        targetSdk = 34
        versionCode = 1
        versionName = "1.0"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        vectorDrawables {
            useSupportLibrary = true
        }
        externalNativeBuild {
            cmake {
                // The Loomo is x86_64 (Atom x7-Z8750), as are the ROS 2 libraries from the AAR.
                abiFilters += "x86_64"
                arguments += "-DANDROID_STL=c++_static"
            }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_1_8
        targetCompatibility = JavaVersion.VERSION_1_8
    }
    kotlinOptions {
        jvmTarget = "1.8"
    }
    buildFeatures {
        compose = true
        // The mic-array helper's interface (IMicArray), from the mic module's sources.
        aidl = true
    }
    sourceSets {
        getByName("main") {
            aidl.srcDir("../mic/src/main/aidl")
        }
    }
    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }
    composeOptions {
        kotlinCompilerExtensionVersion = "1.5.1"
    }
    packaging {
        resources {
            excludes += "/META-INF/{AL2.0,LGPL2.1}"
        }
    }
}

dependencies {
    // Logging framework, used by ROS2 and the Segway modules
    implementation(libs.slf4j)
    implementation(libs.slf4j.android)

    // Restarts the app in a fresh process (NetworkGate.restart)
    implementation(libs.process.phoenix)

    // BEGIN SEGWAY LIBRARIES

    implementation(libs.segway.robot.visionsdk)
    // Dupe of visionsdk, must have been renamed at some point. Lots of duplicate functions if this gets included
    // implementation(libs.segway.robot.vision)
    implementation(libs.segway.robot.speech.sdk)
    implementation(libs.segway.robot.headsdk)
    implementation(libs.segway.robot.basesdk)
    implementation(libs.segway.robot.sensorsdk)
    implementation(libs.segway.robot.support.lib)
    implementation(libs.segway.robot.basicclass)
    implementation(libs.segway.robot.sdkbase)
    /*
    // Not worth the pain. These cause issues with duplicate inclusion of "org.slf4j", and it seems like
    // Kotlin's Gradle DSL doesn't provide good ways to avoid the conflict.
    // Just comment these out, we don't need them / care about them.
    implementation(libs.segway.robot.base.connectivity.sdk) {
        exclude(group = "org.slf4j")
    }
    implementation(libs.segway.robot.robot.connectivity.sdk) {
        exclude(group = "org.slf4j")
    }
    implementation(libs.segway.robot.mobile.connectivity.sdk) {
        exclude(group = "org.slf4j")
    }
    */

    // END SEGWAY LIBRARIES

    // ROS2, pull it from the AAR file
    implementation(group = "", name = "rclandroid-release", ext = "aar") {
        exclude(group = "org.slf4j")
    }

    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.lifecycle.runtime.ktx)
    implementation(libs.androidx.activity.compose)
    implementation(platform(libs.androidx.compose.bom))
    implementation(libs.androidx.ui)
    implementation(libs.androidx.ui.graphics)
    implementation(libs.androidx.ui.tooling.preview)
    implementation(libs.androidx.material3)

    // The following line is optional, as the core library is included indirectly by camera-camera2
    implementation(libs.androidx.camera.camera.core)
    implementation(libs.androidx.camera.camera.camera2)
    // If you want to additionally use the CameraX Lifecycle library
    implementation(libs.androidx.camera.camera.lifecycle)
    // If you want to additionally use the CameraX VideoCapture library
    implementation(libs.androidx.camera.camera.video)
    // If you want to additionally use the CameraX View class
    implementation(libs.androidx.camera.camera.view)
    // If you want to additionally add CameraX ML Kit Vision Integration
    implementation(libs.androidx.camera.camera.mlkit.vision)
    // If you want to additionally use the CameraX Extensions library
    implementation(libs.androidx.camera.camera.extensions)


    testImplementation(libs.junit)
    androidTestImplementation(libs.androidx.junit)
    androidTestImplementation(libs.androidx.espresso.core)
    androidTestImplementation(platform(libs.androidx.compose.bom))
    androidTestImplementation(libs.androidx.ui.test.junit4)
    debugImplementation(libs.androidx.ui.tooling)
    debugImplementation(libs.androidx.ui.test.manifest)
}