// JNI wrapper of WebRTC's audio processing module (webrtc-audio-processing 2.1) configured as an
// acoustic echo canceller (AEC3) only: high-pass filter on, noise suppression and gain control
// off. One render (far end) channel, N capture (near end) channels, processed together
// (multi-channel capture). Used by com.autom8ed.lr2.audio.EchoCanceller, which feeds it 10 ms
// frames; see that class for the contract.
#include <jni.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "api/audio/audio_processing.h"
#include "api/scoped_refptr.h"

namespace {

struct Canceller {
  rtc::scoped_refptr<webrtc::AudioProcessing> apm;
  webrtc::StreamConfig render;
  webrtc::StreamConfig capture;
  int frame;  // samples per channel in one 10 ms frame
  std::vector<int16_t> render_out;  // ProcessReverseStream's output, not used
  // The statistics after the latest frame. APM's GetStatistics() hands over the stats queued at
  // the first frame after the previous call (a one-slot queue), so it is drained every frame.
  webrtc::AudioProcessingStats stats;
};

Canceller* FromHandle(jlong handle) { return reinterpret_cast<Canceller*>(handle); }

double OrNan(const std::optional<double>& v) {
  return v ? *v : std::numeric_limits<double>::quiet_NaN();
}

double OrNan(const std::optional<int32_t>& v) {
  return v ? static_cast<double>(*v) : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_com_autom8ed_lr2_audio_EchoCanceller_nativeCreate(
    JNIEnv*, jclass, jint sample_rate, jint capture_channels) {
  if (sample_rate <= 0 || sample_rate % 100 != 0 || capture_channels < 1) return 0;
  webrtc::AudioProcessing::Config cfg;
  cfg.pipeline.multi_channel_capture = true;
  cfg.pipeline.multi_channel_render = false;
  cfg.echo_canceller.enabled = true;
  cfg.echo_canceller.mobile_mode = false;  // AEC3, not the mobile AECM
  cfg.high_pass_filter.enabled = true;
  cfg.noise_suppression.enabled = false;
  cfg.gain_controller1.enabled = false;
  cfg.gain_controller2.enabled = false;
  rtc::scoped_refptr<webrtc::AudioProcessing> apm =
      webrtc::AudioProcessingBuilder().SetConfig(cfg).Create();
  if (!apm) return 0;
  auto* c = new Canceller{apm, webrtc::StreamConfig(sample_rate, 1),
                          webrtc::StreamConfig(sample_rate, capture_channels), sample_rate / 100,
                          std::vector<int16_t>(sample_rate / 100), {}};
  // Initialise for these formats now, not on the first frame.
  webrtc::ProcessingConfig pc;
  pc.input_stream() = c->capture;
  pc.output_stream() = c->capture;
  pc.reverse_input_stream() = c->render;
  pc.reverse_output_stream() = c->render;
  if (c->apm->Initialize(pc) != webrtc::AudioProcessing::kNoError) {
    delete c;
    return 0;
  }
  return reinterpret_cast<jlong>(c);
}

JNIEXPORT void JNICALL Java_com_autom8ed_lr2_audio_EchoCanceller_nativeDestroy(JNIEnv*, jclass,
                                                                               jlong handle) {
  delete FromHandle(handle);
}

// One 10 ms frame: render [frame] samples, capture and out [frame * channels] interleaved samples.
// Returns 0, or the first nonzero AudioProcessing error code (out then holds what APM wrote, or
// is unchanged). The Kotlin side checks the array sizes.
JNIEXPORT jint JNICALL Java_com_autom8ed_lr2_audio_EchoCanceller_nativeProcess(
    JNIEnv* env, jclass, jlong handle, jshortArray capture, jshortArray render, jshortArray out) {
  Canceller* c = FromHandle(handle);
  if (c == nullptr) return webrtc::AudioProcessing::kNullPointerError;
  const jsize channels = static_cast<jsize>(c->capture.num_channels());
  if (env->GetArrayLength(render) < c->frame || env->GetArrayLength(capture) < c->frame * channels ||
      env->GetArrayLength(out) < c->frame * channels) {
    return webrtc::AudioProcessing::kBadDataLengthError;
  }
  int rc = webrtc::AudioProcessing::kNoError;
  {
    auto* r = static_cast<int16_t*>(env->GetPrimitiveArrayCritical(render, nullptr));
    if (r == nullptr) return webrtc::AudioProcessing::kNullPointerError;
    rc = c->apm->ProcessReverseStream(r, c->render, c->render, c->render_out.data());
    env->ReleasePrimitiveArrayCritical(render, r, JNI_ABORT);
  }
  // The reference (ch5) leads the microphones' echo by about 1 ms: no extra delay to report.
  c->apm->set_stream_delay_ms(0);
  auto* in = static_cast<int16_t*>(env->GetPrimitiveArrayCritical(capture, nullptr));
  if (in == nullptr) return webrtc::AudioProcessing::kNullPointerError;
  auto* o = static_cast<int16_t*>(env->GetPrimitiveArrayCritical(out, nullptr));
  if (o == nullptr) {
    env->ReleasePrimitiveArrayCritical(capture, in, JNI_ABORT);
    return webrtc::AudioProcessing::kNullPointerError;
  }
  const int rc2 = c->apm->ProcessStream(in, c->capture, c->capture, o);
  env->ReleasePrimitiveArrayCritical(out, o, 0);
  env->ReleasePrimitiveArrayCritical(capture, in, JNI_ABORT);
  c->stats = c->apm->GetStatistics();
  return rc != webrtc::AudioProcessing::kNoError ? rc : rc2;
}

// AEC3's statistics after the latest frame into out[0..3]: echo return loss (dB), echo return loss
// enhancement (dB), the estimated delay between reference and capture (ms), divergent filter
// fraction; NaN when unknown. Same thread as nativeProcess.
JNIEXPORT void JNICALL Java_com_autom8ed_lr2_audio_EchoCanceller_nativeStats(JNIEnv* env, jclass,
                                                                             jlong handle,
                                                                             jdoubleArray out) {
  Canceller* c = FromHandle(handle);
  if (c == nullptr || env->GetArrayLength(out) < 4) return;
  const webrtc::AudioProcessingStats& s = c->stats;
  const jdouble v[4] = {OrNan(s.echo_return_loss), OrNan(s.echo_return_loss_enhancement),
                        OrNan(s.delay_ms), OrNan(s.divergent_filter_fraction)};
  env->SetDoubleArrayRegion(out, 0, 4, v);
}

}  // extern "C"
