// The mic-array helper: a tiny app that runs as the system user (android:sharedUserId
// "android.uid.system") so Segway's voice service lets it record the raw microphone array, and
// hands the raw buffers to the bridge app over AIDL. See MicArrayService.
//
// Only an APK signed with the platform key installs as the system user. The Loomo's firmware is
// signed with AOSP's public platform test key, so `./gradlew :mic:platformSignRelease` (or
// platformSignDebug) re-signs the built APK with that key into
// build/outputs/apk/<variant>/mic-platform.apk. The key is read from
// ~/.local/share/aosp-testkey/{platform.pk8,platform.x509.pem} (or -PaospTestKeyDir=<dir>) and is
// never part of this repository.
import java.io.ByteArrayOutputStream

plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.jetbrains.kotlin.android)
}

android {
    namespace = "com.autom8ed.lr2.mic"
    compileSdk = 34

    defaultConfig {
        applicationId = "com.autom8ed.lr2.mic"
        minSdk = 22
        // The Loomo runs Android 5.1 (API 22); a system app gains nothing from a newer target.
        targetSdk = 22
        // The helper's own version, bumped by hand only when the helper changes (not with the
        // bridge app). Compatibility is decided by IMicArray.PROTOCOL_VERSION, named here too.
        versionCode = 1
        versionName = "1.0 (protocol 1)"
    }

    buildTypes {
        release {
            isMinifyEnabled = false
        }
    }
    buildFeatures {
        aidl = true
        buildConfig = false
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_1_8
        targetCompatibility = JavaVersion.VERSION_1_8
    }
    kotlinOptions {
        jvmTarget = "1.8"
    }
    lint {
        // Installed by hand on one robot, never published: the Play target-SDK rule does not apply.
        disable += "ExpiredTargetSdkVersion"
    }
}

dependencies {
    // Only for the voice service's AIDL classes (IRecognizer, IRawDataListener) and the types
    // they name; the SDK's own Recognizer is not used.
    implementation(libs.segway.robot.speech.sdk)
    implementation(libs.segway.robot.support.lib)
    implementation(libs.segway.robot.basicclass)
    implementation(libs.segway.robot.sdkbase)
}

/** SHA-256 of the AOSP platform test key's certificate, which signs the Loomo's firmware. */
val platformCertSha256 = "c8a2e9bccf597c2fb6dc66bee293fc13f2fc47ec77bc6b2b0d52c11f51192ab8"

val aospTestKeyDir: File = (findProperty("aospTestKeyDir") as String?)?.let { file(it) }
    ?: File(System.getProperty("user.home"), ".local/share/aosp-testkey")

fun runTool(vararg cmd: String): String {
    val p = ProcessBuilder(*cmd).redirectErrorStream(true).start()
    val out = ByteArrayOutputStream()
    p.inputStream.copyTo(out)
    val rc = p.waitFor()
    val text = out.toString()
    if (rc != 0) throw GradleException("${cmd.first()} failed (exit $rc):\n$text")
    return text
}

for (variant in listOf("debug", "release")) {
    val cap = variant.replaceFirstChar { it.uppercase() }
    tasks.register("platformSign$cap") {
        group = "build"
        description = "Signs the $variant APK with the AOSP platform test key into mic-platform.apk"
        dependsOn("assemble$cap")
        doLast {
            val apkDir = layout.buildDirectory.dir("outputs/apk/$variant").get().asFile
            val out = File(apkDir, "mic-platform.apk")
            // Never leave an older signed APK behind a failure.
            out.delete()
            val key = File(aospTestKeyDir, "platform.pk8")
            val cert = File(aospTestKeyDir, "platform.x509.pem")
            val missing = listOf(key, cert).filter { !it.isFile }
            if (missing.isNotEmpty()) {
                throw GradleException(
                    "The AOSP platform test key is missing: ${missing.joinToString()}. " +
                        "Put platform.pk8 and platform.x509.pem from AOSP build/make/target/product/security " +
                        "in $aospTestKeyDir, or pass -PaospTestKeyDir=<dir>."
                )
            }
            val input =apkDir.listFiles { f -> f.name.endsWith(".apk") && f.name != out.name }
                ?.singleOrNull()
                ?: throw GradleException("expected one built APK in $apkDir")
            val apksigner = File(
                android.sdkDirectory, "build-tools/${android.buildToolsVersion}/apksigner"
            ).path
            runTool(
                apksigner, "sign",
                "--key", key.path, "--cert", cert.path,
                "--min-sdk-version", "22",
                "--v1-signing-enabled", "true", "--v2-signing-enabled", "true",
                "--v3-signing-enabled", "false", "--v4-signing-enabled", "false",
                "--out", out.path, input.path
            )
            val certs = runTool(apksigner, "verify", "--min-sdk-version", "22", "--print-certs", out.path)
            if (!certs.contains("certificate SHA-256 digest: $platformCertSha256")) {
                throw GradleException("$out is not signed with the AOSP platform test key:\n$certs")
            }
            logger.lifecycle("platform-signed: $out (${out.length()} bytes, cert SHA-256 $platformCertSha256)")
        }
    }
}
