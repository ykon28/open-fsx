// Clean-room sound.dll implementation (real FSX C172 WAV mixer + waveOut fallback)
#include <windows.h>
#include <mmsystem.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

namespace {

bool g_soundInitialized = false;
bool g_noAudioDevice = false;
bool g_muted = false;
double g_listenerPos[3] = {0.0, 0.0, 0.0};
volatile LONG g_engineRpmX10 = 24000;
volatile LONG g_engineThrX100 = 75;
volatile LONG g_stallHorn = 0;
volatile LONG g_flapsTrigger = 0;
volatile LONG g_touchdownTrigger = 0;
volatile LONG g_audioStop = 0;
HANDLE g_audioThread = nullptr;

std::vector<int16_t> g_rpmWavs[4];
std::vector<int16_t> g_stallWav;
std::vector<int16_t> g_flapsWav;

bool load_pcm_wav_mono(const char* path, std::vector<int16_t>& outMono) {
    FILE* fp = nullptr;
    if (fopen_s(&fp, path, "rb") != 0 || !fp) return false;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz < 44) { fclose(fp); return false; }
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    fread(buf.data(), 1, buf.size(), fp);
    fclose(fp);

    if (memcmp(buf.data(), "RIFF", 4) != 0 || memcmp(buf.data() + 8, "WAVE", 4) != 0) return false;
    uint16_t fmtTag = 0, channels = 0, bits = 0;
    size_t pos = 12;
    const uint8_t* pcmData = nullptr;
    uint32_t pcmBytes = 0;
    while (pos + 8 <= buf.size()) {
        uint32_t csz = 0;
        memcpy(&csz, &buf[pos + 4], 4);
        if (pos + 8 + csz > buf.size()) break;
        if (memcmp(&buf[pos], "fmt ", 4) == 0 && csz >= 16) {
            memcpy(&fmtTag, &buf[pos + 8], 2);
            memcpy(&channels, &buf[pos + 10], 2);
            memcpy(&bits, &buf[pos + 22], 2);
        } else if (memcmp(&buf[pos], "data", 4) == 0) {
            pcmData = &buf[pos + 8];
            pcmBytes = csz;
        }
        pos += 8 + csz + (csz & 1u);
    }
    if (fmtTag != 1 || bits != 16 || (channels != 1 && channels != 2) || !pcmData || pcmBytes < 4) return false;

    size_t frames = pcmBytes / (2u * channels);
    outMono.resize(frames);
    const int16_t* s = reinterpret_cast<const int16_t*>(pcmData);
    for (size_t i = 0; i < frames; ++i) {
        if (channels == 2) {
            outMono[i] = static_cast<int16_t>((static_cast<int32_t>(s[i * 2]) + static_cast<int32_t>(s[i * 2 + 1])) / 2);
        } else {
            outMono[i] = s[i];
        }
    }
    // Crossfade tail into head so loop wrap-around is 100% click-free
    constexpr size_t kXfade = 2048;
    if (outMono.size() > kXfade * 2) {
        std::vector<int16_t> looped(outMono.size() - kXfade);
        for (size_t i = 0; i < kXfade; ++i) {
            double t = static_cast<double>(i) / static_cast<double>(kXfade);
            double tail = static_cast<double>(outMono[outMono.size() - kXfade + i]);
            double head = static_cast<double>(outMono[i]);
            looped[i] = static_cast<int16_t>(tail * (1.0 - t) + head * t);
        }
        memcpy(&looped[kXfade], &outMono[kXfade], (looped.size() - kXfade) * sizeof(int16_t));
        outMono.swap(looped);
    }
    return !outMono.empty();
}

static const char* get_fsx_root() {
    static char s_root[MAX_PATH] = {};
    if (s_root[0]) return s_root;
    DWORD n = GetEnvironmentVariableA("FSX_ROOT", s_root, sizeof(s_root));
    if (n == 0 || n >= sizeof(s_root)) {
        _snprintf_s(s_root, sizeof(s_root), _TRUNCATE, "C:\\Program Files (x86)\\Steam\\steamapps\\common\\FSX");
    }
    return s_root;
}

void ensure_c172_wavs_loaded() {
    if (!g_rpmWavs[0].empty()) return;
    static const char* kRelPaths[4] = {
        "SimObjects\\Airplanes\\C172\\sound\\c172_rpm1.wav",
        "SimObjects\\Airplanes\\C172\\sound\\c172_rpm2.wav",
        "SimObjects\\Airplanes\\C172\\sound\\c172_rpm3.wav",
        "SimObjects\\Airplanes\\C172\\sound\\c172_rpm4.wav"
    };
    const char* root = get_fsx_root();
    char path[MAX_PATH] = {};
    for (int i = 0; i < 4; ++i) {
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\%s", root, kRelPaths[i]);
        load_pcm_wav_mono(path, g_rpmWavs[i]);
    }
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\SimObjects\\Airplanes\\C172\\sound\\c172_stallhorn.wav", root);
    load_pcm_wav_mono(path, g_stallWav);
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\SimObjects\\Airplanes\\C172\\sound\\c172_flaps.wav", root);
    load_pcm_wav_mono(path, g_flapsWav);
}

DWORD WINAPI engine_audio_thread(LPVOID) {
    ensure_c172_wavs_loaded();

    WAVEFORMATEX wfx = {};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 1;
    wfx.nSamplesPerSec = 22050;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = 2;
    wfx.nAvgBytesPerSec = 44100;

    HWAVEOUT hwo = nullptr;
    if (waveOutOpen(&hwo, WAVE_MAPPER, &wfx, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR || !hwo) {
        return 0;
    }

    constexpr int kNumBufs = 4;
    constexpr int kSamples = 2048; // ~93 ms per buffer (~370 ms total ring)
    static int16_t bufs[kNumBufs][kSamples] = {};
    WAVEHDR hdrs[kNumBufs] = {};
    for (int i = 0; i < kNumBufs; ++i) {
        hdrs[i].lpData = reinterpret_cast<LPSTR>(bufs[i]);
        hdrs[i].dwBufferLength = sizeof(bufs[i]);
        waveOutPrepareHeader(hwo, &hdrs[i], sizeof(WAVEHDR));
        hdrs[i].dwFlags |= WHDR_DONE;
    }

    size_t wavPos[4] = {0, 0, 0, 0};
    size_t stallPos = 0, flapsPos = 0;
    bool flapsPlaying = false;
    double tdEnv = 0.0, tdPhase = 0.0;
    double phase1 = 0.0, phase2 = 0.0;
    double startupRamp = 0.0;
    double smoothVol = 0.35;
    double smoothW[4] = {0.0, 0.0, 1.0, 0.0};
    constexpr double kTwoPi = 6.28318530717958647692;
    int cur = 0;
    const bool haveRealWavs = (!g_rpmWavs[0].empty() && !g_rpmWavs[1].empty() &&
                               !g_rpmWavs[2].empty() && !g_rpmWavs[3].empty());

    while (InterlockedCompareExchange(&g_audioStop, 0, 0) == 0) {
        if (!(hdrs[cur].dwFlags & WHDR_DONE)) {
            Sleep(5);
            continue;
        }
        double rpm = static_cast<double>(InterlockedCompareExchange(&g_engineRpmX10, 0, 0)) * 0.1;
        double thr = static_cast<double>(InterlockedCompareExchange(&g_engineThrX100, 0, 0)) * 0.01;
        if (rpm < 400.0) rpm = 400.0;

        if (haveRealWavs) {
            double norm = (rpm - 650.0) / 2050.0;
            if (norm < 0.0) norm = 0.0;
            if (norm > 1.0) norm = 1.0;
            double band = norm * 3.0; // 0..3 across c172_rpm1..4
            double targetW[4];
            for (int i = 0; i < 4; ++i) {
                double d = fabs(band - static_cast<double>(i));
                targetW[i] = (d < 1.0) ? (1.0 - d) : 0.0;
            }
            double targetVol = g_muted ? 0.0 : (0.30 + 0.35 * thr);
            bool stallOn = (InterlockedCompareExchange(&g_stallHorn, 0, 0) != 0) && !g_stallWav.empty();
            if (InterlockedExchange(&g_flapsTrigger, 0) != 0 && !g_flapsWav.empty()) {
                flapsPlaying = true;
                flapsPos = 0;
            }
            if (InterlockedExchange(&g_touchdownTrigger, 0) != 0) {
                tdEnv = 1.0;
                tdPhase = 0.0;
            }

            for (int s = 0; s < kSamples; ++s) {
                if (startupRamp < 1.0) {
                    startupRamp += 0.0004;
                    if (startupRamp > 1.0) startupRamp = 1.0;
                }
                smoothVol += 0.001 * (targetVol - smoothVol);
                double mixed = 0.0;
                for (int i = 0; i < 4; ++i) {
                    smoothW[i] += 0.0008 * (targetW[i] - smoothW[i]);
                    if (smoothW[i] > 0.0002) {
                        mixed += static_cast<double>(g_rpmWavs[i][wavPos[i]]) * smoothW[i];
                        wavPos[i] = (wavPos[i] + 1) % g_rpmWavs[i].size();
                    }
                }
                double val = mixed * smoothVol * startupRamp;
                if (stallOn && !g_muted) {
                    val += static_cast<double>(g_stallWav[stallPos]) * 0.32;
                    stallPos = (stallPos + 1) % g_stallWav.size();
                }
                if (flapsPlaying && !g_muted) {
                    val += static_cast<double>(g_flapsWav[flapsPos]) * 0.38;
                    if (++flapsPos >= g_flapsWav.size()) flapsPlaying = false;
                }
                if (tdEnv > 0.001 && !g_muted) {
                    tdPhase += kTwoPi * 68.0 / 22050.0;
                    val += sin(tdPhase) * tdEnv * 9000.0;
                    tdEnv *= 0.9985;
                }
                if (val > 32000.0) val = 32000.0;
                if (val < -32000.0) val = -32000.0;
                bufs[cur][s] = static_cast<int16_t>(val);
            }
        } else {
            double fFiring = (rpm / 60.0) * 2.0;
            double fCrank  = (rpm / 60.0);
            double gain    = (g_muted ? 0.0 : (0.05 + 0.08 * thr));
            for (int s = 0; s < kSamples; ++s) {
                phase1 += kTwoPi * fFiring / 22050.0;
                phase2 += kTwoPi * fCrank / 22050.0;
                if (phase1 >= kTwoPi) phase1 -= kTwoPi;
                if (phase2 >= kTwoPi) phase2 -= kTwoPi;
                double sig = 0.55 * sin(phase1) + 0.25 * sin(phase1 * 2.0) + 0.20 * sin(phase2);
                bufs[cur][s] = static_cast<int16_t>(sig * gain * 20000.0);
            }
        }
        waveOutWrite(hwo, &hdrs[cur], sizeof(WAVEHDR));
        cur = (cur + 1) % kNumBufs;
    }

    waveOutReset(hwo);
    for (int i = 0; i < kNumBufs; ++i) {
        waveOutUnprepareHeader(hwo, &hdrs[i], sizeof(WAVEHDR));
    }
    waveOutClose(hwo);
    return 0;
}

} // namespace

extern "C" {

void __cdecl Sound_Nop(void) {}

int __cdecl Sound_Init(void) {
    UINT numDevs = waveOutGetNumDevs(); // Observed in sound.dll Ordinal 3 (0x20bfe3e0)
    g_noAudioDevice = (numDevs == 0);
    g_muted = g_noAudioDevice;
    InterlockedExchange(&g_audioStop, 0);
    g_soundInitialized = true;
    return 0;
}

void __cdecl Sound_Deinit(void) {
    if (g_audioThread) {
        InterlockedExchange(&g_audioStop, 1);
        WaitForSingleObject(g_audioThread, 500);
        CloseHandle(g_audioThread);
        g_audioThread = nullptr;
    }
    g_soundInitialized = false;
    g_noAudioDevice = false;
}

void __cdecl Sound_UpdateListener(double x, double y, double z, int muteFlag) {
    if (!g_soundInitialized) return;
    g_listenerPos[0] = x;
    g_listenerPos[1] = y;
    g_listenerPos[2] = z;
    g_muted = (muteFlag != 0) || g_noAudioDevice;
}

int __cdecl Sound_IsMuted(void) {
    return g_muted ? 1 : 0;
}

void __cdecl Sound_SetEngineState(double rpm, double throttle) {
    if (!g_soundInitialized) return;
    InterlockedExchange(&g_engineRpmX10, static_cast<LONG>(rpm * 10.0));
    InterlockedExchange(&g_engineThrX100, static_cast<LONG>(throttle * 100.0));
    if (!g_muted && !g_noAudioDevice && !g_audioThread) {
        g_audioThread = CreateThread(nullptr, 0, engine_audio_thread, nullptr, 0, nullptr);
        if (g_audioThread) {
            SetThreadPriority(g_audioThread, THREAD_PRIORITY_ABOVE_NORMAL);
            SetThreadIdealProcessor(g_audioThread, 4); // Prefer E-core on hybrid CPUs
        }
    }
}

void __cdecl Sound_SetFlightWarnings(int stallHorn, int flapsTrigger, int touchdownTrigger) {
    if (!g_soundInitialized) return;
    InterlockedExchange(&g_stallHorn, stallHorn ? 1 : 0);
    if (flapsTrigger) InterlockedExchange(&g_flapsTrigger, 1);
    if (touchdownTrigger) InterlockedExchange(&g_touchdownTrigger, 1);
}

} // extern "C"
