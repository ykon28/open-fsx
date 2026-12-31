// Clean-room sound.dll implementation (real FSX C172 WAV mixer + waveOut fallback)
#include <windows.h>
#include <mmsystem.h>
#include <sapi.h>
#include <ctype.h>
#include <math.h>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>

namespace {

struct FSX_SpatialSoundSource {
    int    kind; // 0 = Prop AI, 1 = Jet AI
    double x, y, z;
    double speedKts;
};

bool g_soundInitialized = false;
bool g_noAudioDevice = false;
bool g_muted = false;
double g_listenerPos[3] = {0.0, 0.0, 0.0};
double g_listenerHdgDeg = 0.0;
volatile LONG g_engineRpmX10 = 24000;
volatile LONG g_engineThrX100 = 75;
volatile LONG g_stallHorn = 0;
volatile LONG g_flapsTrigger = 0;
volatile LONG g_touchdownTrigger = 0;
volatile LONG g_iasX10 = 0;
volatile LONG g_onGround = 0;
volatile LONG g_gearMoving = 0;
volatile LONG g_interiorView = 1;
volatile LONG g_starterOn = 0;
volatile LONG g_engineRunning = 1;
volatile LONG g_audioStop = 0;
HANDLE g_audioThread = nullptr;
std::mutex g_soundMutex;

// Asynchronous SAPI TTS radio voice worker
HANDLE g_ttsThread = nullptr;
std::mutex g_ttsMutex;
std::condition_variable g_ttsCv;
std::deque<std::wstring> g_ttsQueue;
bool g_ttsStop = false;

DWORD WINAPI atc_tts_thread(LPVOID) {
    const HRESULT hrCo = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    ISpVoice* pVoice = nullptr;
    HRESULT hr = CoCreateInstance(CLSID_SpVoice, nullptr, CLSCTX_ALL, IID_ISpVoice,
                                  reinterpret_cast<void**>(&pVoice));
    if (SUCCEEDED(hr) && pVoice) {
        pVoice->SetVolume(85);
        pVoice->SetRate(1); // Slightly brisk ATC radio cadence
    }
    while (true) {
        std::wstring msg;
        {
            std::unique_lock<std::mutex> lk(g_ttsMutex);
            g_ttsCv.wait(lk, [] { return g_ttsStop || !g_ttsQueue.empty(); });
            if (g_ttsStop) break;
            msg = std::move(g_ttsQueue.front());
            g_ttsQueue.pop_front();
        }
        if (pVoice && !g_muted && !g_noAudioDevice && !msg.empty()) {
            pVoice->Speak(msg.c_str(), SPF_IS_NOT_XML | SPF_PURGEBEFORESPEAK, nullptr);
        }
    }
    if (pVoice) pVoice->Release();
    if (SUCCEEDED(hrCo)) CoUninitialize();
    return 0;
}

struct SoundLayer {
    std::vector<int16_t> wav;
    int    viewpoint = 0; // 0 = both, 1 = interior, 2 = exterior
    bool   hasRparams = false;
    double rX0 = 0.0, rY0 = 1.0, rX1 = 1.0, rY1 = 1.0;
    bool   hasVparams = false;
    double vX[8] = {}, vY[8] = {};
    int    vCount = 0;
    double pos = 0.0;
    double smoothGain = 0.0;

    double evalRate(double norm) const {
        if (!hasRparams) return 1.0;
        if (norm <= rX0 || rX1 <= rX0) return rY0;
        if (norm >= rX1) return rY1;
        double t = (norm - rX0) / (rX1 - rX0);
        double r = rY0 + t * (rY1 - rY0);
        if (r < 0.4) r = 0.4;
        if (r > 2.5) r = 2.5;
        return r;
    }

    double evalVol(double norm) const {
        if (!hasVparams || vCount < 2) return 0.5;
        if (norm <= vX[0]) return vY[0] * 0.01;
        if (norm >= vX[vCount - 1]) return vY[vCount - 1] * 0.01;
        for (int i = 0; i + 1 < vCount; ++i) {
            if (norm >= vX[i] && norm <= vX[i + 1]) {
                double dx = vX[i + 1] - vX[i];
                double t = (dx > 1e-6) ? ((norm - vX[i]) / dx) : 0.0;
                return (vY[i] + t * (vY[i + 1] - vY[i])) * 0.01;
            }
        }
        return 0.0;
    }
};

std::vector<SoundLayer> g_engineLayers;
std::vector<int16_t> g_rpmWavs[4];
std::vector<int16_t> g_stallWav;
std::vector<int16_t> g_flapsWav;
std::vector<int16_t> g_windWav;
std::vector<int16_t> g_touchWav;
std::vector<int16_t> g_starterWav;
std::vector<int16_t> g_gearWav;
std::vector<int16_t> g_aiPropWav;
std::vector<int16_t> g_aiJetWav;
std::vector<FSX_SpatialSoundSource> g_spatialSources;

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
    uint16_t fmtTag = 0, channels = 0, blockAlign = 0, bits = 0;
    uint16_t adpcmNumCoefs = 0;
    int16_t adpcmCoef1[16] = {}, adpcmCoef2[16] = {};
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
            memcpy(&blockAlign, &buf[pos + 20], 2);
            memcpy(&bits, &buf[pos + 22], 2);
            if (fmtTag == 2 && csz >= 22) {
                memcpy(&adpcmNumCoefs, &buf[pos + 28], 2);
                if (adpcmNumCoefs > 16) adpcmNumCoefs = 16;
                for (uint16_t ci = 0; ci < adpcmNumCoefs && (size_t)(22 + (ci + 1) * 4) <= csz; ++ci) {
                    memcpy(&adpcmCoef1[ci], &buf[pos + 8 + 22 + ci * 4], 2);
                    memcpy(&adpcmCoef2[ci], &buf[pos + 8 + 22 + ci * 4 + 2], 2);
                }
            }
        } else if (memcmp(&buf[pos], "data", 4) == 0) {
            pcmData = &buf[pos + 8];
            pcmBytes = csz;
        }
        pos += 8 + csz + (csz & 1u);
    }
    if ((channels != 1 && channels != 2) || !pcmData || pcmBytes < 4) return false;

    if (fmtTag == 1 && bits == 16) {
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
    } else if (fmtTag == 2 && bits == 4 && blockAlign >= 7u * channels) {
        // Standard Microsoft ADPCM (used by FSX B737-800 and most jet/prop sound sets)
        static const int32_t kAdaptTable[16] = {
            230, 230, 230, 230, 307, 409, 512, 614,
            768, 614, 512, 409, 307, 230, 230, 230
        };
        static const int16_t kDefaultC1[7] = {256, 512, 0, 192, 240, 460, 392};
        static const int16_t kDefaultC2[7] = {0, -256, 0, 64, 0, -208, -232};
        auto getCoef = [&](int pred, int which) -> int32_t {
            if (pred < 0) pred = 0;
            if (pred < adpcmNumCoefs) return which == 0 ? adpcmCoef1[pred] : adpcmCoef2[pred];
            if (pred < 7) return which == 0 ? kDefaultC1[pred] : kDefaultC2[pred];
            return 0;
        };
        auto clamp16 = [](int32_t v) -> int16_t {
            if (v > 32767) return 32767;
            if (v < -32768) return -32768;
            return static_cast<int16_t>(v);
        };
        outMono.clear();
        size_t numBlocks = pcmBytes / blockAlign;
        outMono.reserve(numBlocks * (blockAlign * 2));
        for (size_t bi = 0; bi < numBlocks; ++bi) {
            const uint8_t* blk = pcmData + bi * blockAlign;
            size_t hdrBytes = 7u * channels;
            if (hdrBytes > blockAlign) break;
            int pred[2] = {0, 0};
            int32_t delta[2] = {16, 16};
            int16_t s1[2] = {0, 0}, s2[2] = {0, 0};
            size_t hp = 0;
            for (uint16_t c = 0; c < channels; ++c) pred[c] = blk[hp++];
            for (uint16_t c = 0; c < channels; ++c) { int16_t d = 0; memcpy(&d, blk + hp, 2); hp += 2; delta[c] = d; }
            for (uint16_t c = 0; c < channels; ++c) { memcpy(&s1[c], blk + hp, 2); hp += 2; }
            for (uint16_t c = 0; c < channels; ++c) { memcpy(&s2[c], blk + hp, 2); hp += 2; }
            // Initial two samples per channel (s2 is older, s1 is newer)
            outMono.push_back(channels == 2 ? static_cast<int16_t>((static_cast<int32_t>(s2[0]) + s2[1]) / 2) : s2[0]);
            outMono.push_back(channels == 2 ? static_cast<int16_t>((static_cast<int32_t>(s1[0]) + s1[1]) / 2) : s1[0]);
            int ch = 0;
            for (size_t p = hdrBytes; p < blockAlign; ++p) {
                uint8_t byte = blk[p];
                for (int nb = 0; nb < 2; ++nb) {
                    int nibble = (nb == 0) ? ((byte >> 4) & 0x0F) : (byte & 0x0F);
                    int signedN = (nibble >= 8) ? (nibble - 16) : nibble;
                    int32_t c1 = getCoef(pred[ch], 0);
                    int32_t c2 = getCoef(pred[ch], 1);
                    int32_t predictor = (static_cast<int32_t>(s1[ch]) * c1 + static_cast<int32_t>(s2[ch]) * c2) / 256;
                    int32_t sample = predictor + signedN * delta[ch];
                    int16_t clamped = clamp16(sample);
                    s2[ch] = s1[ch];
                    s1[ch] = clamped;
                    delta[ch] = (kAdaptTable[nibble] * delta[ch]) / 256;
                    if (delta[ch] < 16) delta[ch] = 16;
                    if (channels == 1) {
                        outMono.push_back(clamped);
                    } else if (ch == 1) {
                        outMono.push_back(static_cast<int16_t>((static_cast<int32_t>(s1[0]) + s1[1]) / 2));
                    }
                    ch = (ch + 1) % channels;
                }
            }
        }
    } else {
        return false;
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

bool load_sound_file_with_fallback(const char* dir, const char* baseName, std::vector<int16_t>& outMono) {
    if (!baseName || !*baseName) return false;
    char path[MAX_PATH] = {};
    if (dir && *dir) {
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\%s", dir, baseName);
        if (load_pcm_wav_mono(path, outMono)) return true;
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\%s.wav", dir, baseName);
        if (load_pcm_wav_mono(path, outMono)) return true;
    }
    const char* root = get_fsx_root();
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Sound\\%s", root, baseName);
    if (load_pcm_wav_mono(path, outMono)) return true;
    _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Sound\\%s.wav", root, baseName);
    return load_pcm_wav_mono(path, outMono);
}

void load_sound_set_dir(const char* soundDir) {
    const char* root = get_fsx_root();
    char c172Dir[MAX_PATH] = {};
    _snprintf_s(c172Dir, sizeof(c172Dir), _TRUNCATE, "%s\\SimObjects\\Airplanes\\C172\\sound", root);
    std::string activeDir = (soundDir && *soundDir) ? soundDir : c172Dir;

    // Parse sound.cfg (handles [FLTSIM] alias=... and full COMBUSTION / JET_WHINE layers with vparams/rparams/viewpoint)
    struct RawLayerSpec {
        std::string filename;
        int viewpoint = 0;
        bool hasRparams = false;
        double rX0 = 0.0, rY0 = 1.0, rX1 = 1.0, rY1 = 1.0;
        bool hasVparams = false;
        double vX[8] = {}, vY[8] = {};
        int vCount = 0;
    };
    auto parseCsvDoubles = [](const char* s, double* out, int maxN) -> int {
        int n = 0;
        const char* p = s;
        while (*p && n < maxN) {
            while (*p && (*p == ' ' || *p == '\t' || *p == ',')) ++p;
            if (!*p) break;
            char* endp = nullptr;
            out[n++] = strtod(p, &endp);
            if (endp == p) break;
            p = endp;
        }
        return n;
    };
    char cfgPath[MAX_PATH] = {};
    _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\sound.cfg", activeDir.c_str());
    std::string rpmNames[4], starterName, flapsName, stallName, touchName, windName, gearName;
    std::vector<RawLayerSpec> layerSpecs;
    for (int pass = 0; pass < 2; ++pass) {
        FILE* fp = nullptr;
        if (fopen_s(&fp, cfgPath, "r") != 0 || !fp) break;
        char line[512] = {}, sec[64] = {}, aliasDir[256] = {};
        int curLayerIdx = -1;
        auto isEngLayerSec = [](const char* s) -> bool {
            return (strncmp(s, "combustion.1.", 13) == 0 || strncmp(s, "jet_whine.1.", 12) == 0);
        };
        while (fgets(line, sizeof(line), fp)) {
            if (char* sc = strchr(line, ';')) *sc = '\0';
            if (char* sl = strstr(line, "//")) *sl = '\0';
            char* p = line;
            while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
            size_t l = strlen(p);
            while (l > 0 && isspace(static_cast<unsigned char>(p[l - 1]))) p[--l] = '\0';
            if (!p[0]) continue;
            if (p[0] == '[') {
                if (char* rb = strchr(p, ']')) {
                    *rb = '\0';
                    _snprintf_s(sec, sizeof(sec), _TRUNCATE, "%s", p + 1);
                    for (char* c = sec; *c; ++c) *c = static_cast<char>(tolower(static_cast<unsigned char>(*c)));
                    if (isEngLayerSec(sec) && layerSpecs.size() < 24) {
                        layerSpecs.emplace_back();
                        curLayerIdx = static_cast<int>(layerSpecs.size()) - 1;
                    } else {
                        curLayerIdx = -1;
                    }
                }
                continue;
            }
            char* eq = strchr(p, '=');
            if (!eq) continue;
            *eq = '\0';
            char* k = p; char* v = eq + 1;
            while (*k && isspace(static_cast<unsigned char>(*k))) ++k;
            size_t kl = strlen(k); while (kl > 0 && isspace(static_cast<unsigned char>(k[kl - 1]))) k[--kl] = '\0';
            while (*v && isspace(static_cast<unsigned char>(*v))) ++v;
            size_t vl = strlen(v); while (vl > 0 && isspace(static_cast<unsigned char>(v[vl - 1]))) v[--vl] = '\0';

            if (strcmp(sec, "fltsim") == 0 && _stricmp(k, "alias") == 0 && *v) {
                _snprintf_s(aliasDir, sizeof(aliasDir), _TRUNCATE, "%s\\SimObjects\\Airplanes\\%s", root, v);
                break;
            }
            if (curLayerIdx >= 0) {
                RawLayerSpec& sp = layerSpecs[static_cast<size_t>(curLayerIdx)];
                if (_stricmp(k, "filename") == 0 && *v) sp.filename = v;
                else if (_stricmp(k, "viewpoint") == 0) sp.viewpoint = atoi(v);
                else if (_stricmp(k, "rparams") == 0) {
                    double vals[4] = {};
                    if (parseCsvDoubles(v, vals, 4) == 4) {
                        sp.hasRparams = true;
                        sp.rX0 = vals[0]; sp.rY0 = vals[1]; sp.rX1 = vals[2]; sp.rY1 = vals[3];
                    }
                } else if (_stricmp(k, "vparams") == 0) {
                    double vals[16] = {};
                    int cnt = parseCsvDoubles(v, vals, 16) / 2;
                    if (cnt >= 2) {
                        sp.hasVparams = true;
                        sp.vCount = cnt;
                        for (int vi = 0; vi < cnt; ++vi) {
                            sp.vX[vi] = vals[vi * 2];
                            sp.vY[vi] = vals[vi * 2 + 1];
                        }
                    }
                }
            }
            if (_stricmp(k, "filename") != 0 || !*v) continue;
            if ((strncmp(sec, "combustion.1.", 13) == 0 || strncmp(sec, "jet_whine.1.", 12) == 0)) {
                const char* dot = strrchr(sec, '.');
                int idx = dot ? atoi(dot + 1) : 0;
                if (idx >= 0 && idx < 4 && rpmNames[idx].empty()) rpmNames[idx] = v;
            } else if ((strcmp(sec, "starter") == 0 || strcmp(sec, "startera") == 0) && starterName.empty()) starterName = v;
            else if ((strcmp(sec, "flaps") == 0 || strcmp(sec, "flaps.0") == 0) && flapsName.empty()) flapsName = v;
            else if (strcmp(sec, "stall_warning") == 0 && stallName.empty()) stallName = v;
            else if (strcmp(sec, "touchdown") == 0 && touchName.empty()) touchName = v;
            else if (strcmp(sec, "wind_sound") == 0 && windName.empty()) windName = v;
            else if ((strcmp(sec, "gear_down") == 0 || strcmp(sec, "gear_up") == 0) && gearName.empty()) gearName = v;
        }
        fclose(fp);
        if (aliasDir[0] && pass == 0) {
            layerSpecs.clear();
            activeDir = aliasDir;
            _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\sound.cfg", activeDir.c_str());
        } else {
            break;
        }
    }

    std::vector<SoundLayer> nextLayers;
    for (const auto& sp : layerSpecs) {
        if (sp.filename.empty()) continue;
        SoundLayer lay;
        if (load_sound_file_with_fallback(activeDir.c_str(), sp.filename.c_str(), lay.wav) && !lay.wav.empty()) {
            lay.viewpoint = sp.viewpoint;
            lay.hasRparams = sp.hasRparams;
            lay.rX0 = sp.rX0; lay.rY0 = sp.rY0; lay.rX1 = sp.rX1; lay.rY1 = sp.rY1;
            lay.hasVparams = sp.hasVparams;
            lay.vCount = sp.vCount;
            for (int vi = 0; vi < sp.vCount; ++vi) { lay.vX[vi] = sp.vX[vi]; lay.vY[vi] = sp.vY[vi]; }
            nextLayers.push_back(std::move(lay));
        }
    }

    std::vector<int16_t> nextRpm[4], nextStall, nextFlaps, nextWind, nextTouch, nextStart, nextGear;
    for (int i = 0; i < 4; ++i) {
        if (!rpmNames[i].empty()) load_sound_file_with_fallback(activeDir.c_str(), rpmNames[i].c_str(), nextRpm[i]);
    }
    if (nextRpm[0].empty() && nextLayers.empty()) {
        static const char* kDef[4] = {"c172_rpm1", "c172_rpm2", "c172_rpm3", "c172_rpm4"};
        for (int i = 0; i < 4; ++i) load_sound_file_with_fallback(c172Dir, kDef[i], nextRpm[i]);
    } else if (!nextRpm[0].empty()) {
        for (int i = 1; i < 4; ++i) {
            if (nextRpm[i].empty()) nextRpm[i] = nextRpm[i - 1];
        }
    }
    if (!stallName.empty()) load_sound_file_with_fallback(activeDir.c_str(), stallName.c_str(), nextStall);
    if (nextStall.empty()) load_sound_file_with_fallback(c172Dir, "c172_stallhorn", nextStall);
    if (!flapsName.empty()) load_sound_file_with_fallback(activeDir.c_str(), flapsName.c_str(), nextFlaps);
    if (nextFlaps.empty()) load_sound_file_with_fallback(c172Dir, "c172_flaps", nextFlaps);
    if (!windName.empty()) load_sound_file_with_fallback(activeDir.c_str(), windName.c_str(), nextWind);
    if (nextWind.empty()) load_sound_file_with_fallback(nullptr, "airframe_wind", nextWind);
    if (!touchName.empty()) load_sound_file_with_fallback(activeDir.c_str(), touchName.c_str(), nextTouch);
    if (nextTouch.empty()) load_sound_file_with_fallback(nullptr, "bmtouch1", nextTouch);
    if (!starterName.empty()) load_sound_file_with_fallback(activeDir.c_str(), starterName.c_str(), nextStart);
    if (nextStart.empty()) load_sound_file_with_fallback(c172Dir, "c172_starter", nextStart);
    if (!gearName.empty()) load_sound_file_with_fallback(activeDir.c_str(), gearName.c_str(), nextGear);

    std::lock_guard<std::mutex> lock(g_soundMutex);
    g_engineLayers.swap(nextLayers);
    for (int i = 0; i < 4; ++i) g_rpmWavs[i].swap(nextRpm[i]);
    g_stallWav.swap(nextStall);
    g_flapsWav.swap(nextFlaps);
    g_windWav.swap(nextWind);
    g_touchWav.swap(nextTouch);
    g_starterWav.swap(nextStart);
    g_gearWav.swap(nextGear);
    if (g_aiPropWav.empty()) load_sound_file_with_fallback(nullptr, "ai_singleprop01", g_aiPropWav);
    if (g_aiJetWav.empty())  load_sound_file_with_fallback(nullptr, "ai_lgjet01", g_aiJetWav);
}

void ensure_c172_wavs_loaded() {
    {
        std::lock_guard<std::mutex> lock(g_soundMutex);
        if (!g_engineLayers.empty() || !g_rpmWavs[0].empty()) return;
    }
    load_sound_set_dir(nullptr);
}

DWORD WINAPI engine_audio_thread(LPVOID) {
    ensure_c172_wavs_loaded();

    WAVEFORMATEX wfx = {};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 2; // Stereo spatial output
    wfx.nSamplesPerSec = 22050;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = 4;
    wfx.nAvgBytesPerSec = 88200;

    HWAVEOUT hwo = nullptr;
    if (waveOutOpen(&hwo, WAVE_MAPPER, &wfx, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR || !hwo) {
        return 0;
    }

    constexpr int kNumBufs = 4;
    constexpr int kSamples = 2048; // stereo frames (~93 ms per buffer)
    static int16_t bufs[kNumBufs][kSamples * 2] = {};
    WAVEHDR hdrs[kNumBufs] = {};
    for (int i = 0; i < kNumBufs; ++i) {
        hdrs[i].lpData = reinterpret_cast<LPSTR>(bufs[i]);
        hdrs[i].dwBufferLength = sizeof(bufs[i]);
        waveOutPrepareHeader(hwo, &hdrs[i], sizeof(WAVEHDR));
        hdrs[i].dwFlags |= WHDR_DONE;
    }

    size_t wavPos[4] = {0, 0, 0, 0};
    size_t stallPos = 0, flapsPos = 0, windPos = 0, touchPos = 0, startPos = 0, gearPos = 0;
    size_t aiPropPos = 0, aiJetPos = 0;
    bool flapsPlaying = false, touchPlaying = false;
    double startupRamp = 0.0;
    double smoothVol = 0.35;
    double smoothW[4] = {0.0, 0.0, 1.0, 0.0};
    int cur = 0;

    while (InterlockedCompareExchange(&g_audioStop, 0, 0) == 0) {
        if (!(hdrs[cur].dwFlags & WHDR_DONE)) {
            Sleep(5);
            continue;
        }
        double rpm = static_cast<double>(InterlockedCompareExchange(&g_engineRpmX10, 0, 0)) * 0.1;
        double thr = static_cast<double>(InterlockedCompareExchange(&g_engineThrX100, 0, 0)) * 0.01;
        double ias = static_cast<double>(InterlockedCompareExchange(&g_iasX10, 0, 0)) * 0.1;
        bool interior = (InterlockedCompareExchange(&g_interiorView, 1, 1) != 0);
        bool starterOn = (InterlockedCompareExchange(&g_starterOn, 0, 0) != 0);
        bool engRun = (InterlockedCompareExchange(&g_engineRunning, 1, 1) != 0);
        bool gearMov = (InterlockedCompareExchange(&g_gearMoving, 0, 0) != 0);
        if (rpm < 200.0) rpm = 200.0;

        double norm = (rpm - 650.0) / 2050.0;
        if (norm < 0.0) norm = 0.0; else if (norm > 1.0) norm = 1.0;
        double band = norm * 3.0;
        double targetW[4];
        for (int i = 0; i < 4; ++i) {
            double d = fabs(band - static_cast<double>(i));
            targetW[i] = (d < 1.0) ? (1.0 - d) : 0.0;
        }
        double targetVol = g_muted ? 0.0 : ((engRun ? (0.28 + 0.36 * thr) : 0.06) * (interior ? 0.85 : 1.05));
        double windGain = g_muted ? 0.0 : (ias > 35.0 ? ((ias - 35.0) / 140.0) * 0.32 : 0.0);
        if (windGain > 0.35) windGain = 0.35;

        std::lock_guard<std::mutex> lock(g_soundMutex);
        const bool haveRealWavs = (!g_rpmWavs[0].empty() && !g_rpmWavs[1].empty() &&
                                   !g_rpmWavs[2].empty() && !g_rpmWavs[3].empty());
        bool stallOn = (InterlockedCompareExchange(&g_stallHorn, 0, 0) != 0) && !g_stallWav.empty();
        if (InterlockedExchange(&g_flapsTrigger, 0) != 0 && !g_flapsWav.empty()) { flapsPlaying = true; flapsPos = 0; }
        if (InterlockedExchange(&g_touchdownTrigger, 0) != 0 && !g_touchWav.empty()) { touchPlaying = true; touchPos = 0; }

        // Compute spatial left/right gains for closest AI Prop and AI Jet
        double aiPropL = 0.0, aiPropR = 0.0, aiJetL = 0.0, aiJetR = 0.0;
        if (!g_muted && !g_spatialSources.empty()) {
            double hRad = g_listenerHdgDeg * 0.017453292519943295;
            double rx = cos(hRad), rz = -sin(hRad); // listener right vector in East(X)/North(Z)
            for (const auto& src : g_spatialSources) {
                double dx = src.x - g_listenerPos[0], dy = src.y - g_listenerPos[1], dz = src.z - g_listenerPos[2];
                double dist = sqrt(dx * dx + dy * dy + dz * dz);
                if (dist > 2500.0 || dist < 1.0) continue;
                double atten = 0.45 / (1.0 + (dist / 130.0) * (dist / 130.0));
                double pan = (dx * rx + dz * rz) / dist; // -1 left .. +1 right
                double gl = atten * sqrt(0.5 * (1.0 - pan));
                double gr = atten * sqrt(0.5 * (1.0 + pan));
                if (src.kind == 1) { if (gl + gr > aiJetL + aiJetR) { aiJetL = gl; aiJetR = gr; } }
                else               { if (gl + gr > aiPropL + aiPropR) { aiPropL = gl; aiPropR = gr; } }
            }
        }

        for (int s = 0; s < kSamples; ++s) {
            if (startupRamp < 1.0) { startupRamp += 0.0004; if (startupRamp > 1.0) startupRamp = 1.0; }
            smoothVol += 0.001 * (targetVol - smoothVol);
            double center = 0.0;
            if (!g_engineLayers.empty()) {
                double mixed = 0.0;
                double activeSum = 0.0;
                for (auto& lay : g_engineLayers) {
                    bool viewMatch = (lay.viewpoint == 0) ||
                                     (interior && lay.viewpoint == 1) ||
                                     (!interior && lay.viewpoint == 2);
                    double tg = viewMatch ? lay.evalVol(norm) : 0.0;
                    lay.smoothGain += 0.0012 * (tg - lay.smoothGain);
                    if (lay.smoothGain > 0.001 && !lay.wav.empty()) {
                        size_t sz = lay.wav.size();
                        size_t i0 = static_cast<size_t>(lay.pos) % sz;
                        size_t i1 = (i0 + 1) % sz;
                        double frac = lay.pos - floor(lay.pos);
                        double smp = (1.0 - frac) * lay.wav[i0] + frac * lay.wav[i1];
                        mixed += smp * lay.smoothGain;
                        activeSum += lay.smoothGain;
                        lay.pos += lay.evalRate(norm);
                        if (lay.pos >= static_cast<double>(sz)) lay.pos -= static_cast<double>(sz);
                    }
                }
                double normScale = (activeSum > 1.25) ? (1.25 / activeSum) : 1.0;
                center = mixed * normScale * smoothVol * startupRamp;
            } else if (haveRealWavs) {
                double mixed = 0.0;
                for (int i = 0; i < 4; ++i) {
                    smoothW[i] += 0.0008 * (targetW[i] - smoothW[i]);
                    if (smoothW[i] > 0.0002) {
                        mixed += static_cast<double>(g_rpmWavs[i][wavPos[i]]) * smoothW[i];
                        wavPos[i] = (wavPos[i] + 1) % g_rpmWavs[i].size();
                    }
                }
                center = mixed * smoothVol * startupRamp;
            }
            if (starterOn && !g_starterWav.empty() && !g_muted) {
                center += static_cast<double>(g_starterWav[startPos]) * 0.40;
                startPos = (startPos + 1) % g_starterWav.size();
            }
            if (windGain > 0.005 && !g_windWav.empty()) {
                center += static_cast<double>(g_windWav[windPos]) * windGain;
                windPos = (windPos + 1) % g_windWav.size();
            }
            if (stallOn) {
                center += static_cast<double>(g_stallWav[stallPos]) * 0.32;
                stallPos = (stallPos + 1) % g_stallWav.size();
            }
            if (flapsPlaying) {
                center += static_cast<double>(g_flapsWav[flapsPos]) * 0.38;
                if (++flapsPos >= g_flapsWav.size()) flapsPlaying = false;
            }
            if (gearMov && !g_gearWav.empty() && !g_muted) {
                center += static_cast<double>(g_gearWav[gearPos]) * 0.32;
                gearPos = (gearPos + 1) % g_gearWav.size();
            }
            if (touchPlaying) {
                center += static_cast<double>(g_touchWav[touchPos]) * 0.50;
                if (++touchPos >= g_touchWav.size()) touchPlaying = false;
            }

            double valL = center, valR = center;
            if ((aiPropL + aiPropR) > 0.002 && !g_aiPropWav.empty()) {
                double smp = static_cast<double>(g_aiPropWav[aiPropPos]);
                valL += smp * aiPropL; valR += smp * aiPropR;
                aiPropPos = (aiPropPos + 1) % g_aiPropWav.size();
            }
            if ((aiJetL + aiJetR) > 0.002 && !g_aiJetWav.empty()) {
                double smp = static_cast<double>(g_aiJetWav[aiJetPos]);
                valL += smp * aiJetL; valR += smp * aiJetR;
                aiJetPos = (aiJetPos + 1) % g_aiJetWav.size();
            }

            if (valL > 32000.0) valL = 32000.0; else if (valL < -32000.0) valL = -32000.0;
            if (valR > 32000.0) valR = 32000.0; else if (valR < -32000.0) valR = -32000.0;
            bufs[cur][s * 2 + 0] = static_cast<int16_t>(valL);
            bufs[cur][s * 2 + 1] = static_cast<int16_t>(valR);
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
    {
        std::lock_guard<std::mutex> lk(g_ttsMutex);
        g_ttsStop = true;
        g_ttsQueue.clear();
    }
    g_ttsCv.notify_all();
    if (g_ttsThread) {
        WaitForSingleObject(g_ttsThread, 1500);
        CloseHandle(g_ttsThread);
        g_ttsThread = nullptr;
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

int __cdecl Sound_LoadAircraftSoundSet(const char* soundDir) {
    if (!g_soundInitialized) return -1;
    load_sound_set_dir(soundDir);
    return 0;
}

void __cdecl Sound_UpdateSpatialSources(const FSX_SpatialSoundSource* list, int count, double listenerHdgDeg) {
    if (!g_soundInitialized) return;
    std::lock_guard<std::mutex> lock(g_soundMutex);
    g_listenerHdgDeg = listenerHdgDeg;
    g_spatialSources.clear();
    if (list && count > 0) {
        int n = (count > 24) ? 24 : count;
        g_spatialSources.assign(list, list + n);
    }
}

void __cdecl Sound_SetEnvState(double iasKts, int onGround, int gearMoving, int isInteriorView, int starterOn, int engineRunning) {
    if (!g_soundInitialized) return;
    InterlockedExchange(&g_iasX10, static_cast<LONG>(iasKts * 10.0));
    InterlockedExchange(&g_onGround, onGround ? 1 : 0);
    InterlockedExchange(&g_gearMoving, gearMoving ? 1 : 0);
    InterlockedExchange(&g_interiorView, isInteriorView ? 1 : 0);
    InterlockedExchange(&g_starterOn, starterOn ? 1 : 0);
    InterlockedExchange(&g_engineRunning, engineRunning ? 1 : 0);
}

int __cdecl Sound_SpeakAtc(const char* text, double /*freqMhz*/) {
    if (!g_soundInitialized || !text || !text[0] || g_muted || g_noAudioDevice) return 0;
    const int n = MultiByteToWideChar(CP_UTF8, 0, text, -1, nullptr, 0);
    if (n <= 1) return 0;
    std::wstring w(static_cast<size_t>(n - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text, -1, &w[0], n);
    {
        std::lock_guard<std::mutex> lk(g_ttsMutex);
        if (!g_ttsThread) {
            g_ttsStop = false;
            g_ttsThread = CreateThread(nullptr, 0, atc_tts_thread, nullptr, 0, nullptr);
        }
        // Keep queue fresh: replace older pending radio calls if flooded
        if (g_ttsQueue.size() >= 3) g_ttsQueue.pop_front();
        g_ttsQueue.push_back(std::move(w));
    }
    g_ttsCv.notify_one();
    return 1;
}

DWORD WINAPI ap_disconnect_tone_thread(LPVOID) {
    // Synthesized Boeing 737-style cavalry-charge dual-tone wail (1.1 s, 22.05 kHz mono PCM)
    constexpr int kSr = 22050;
    constexpr int kSamples = kSr * 11 / 10;
    std::vector<uint8_t> wav(44 + kSamples * 2);
    auto wr32 = [&](size_t o, uint32_t v) { memcpy(&wav[o], &v, 4); };
    auto wr16 = [&](size_t o, uint16_t v) { memcpy(&wav[o], &v, 2); };
    memcpy(&wav[0], "RIFF", 4); wr32(4, static_cast<uint32_t>(36 + kSamples * 2));
    memcpy(&wav[8], "WAVE", 4); memcpy(&wav[12], "fmt ", 4);
    wr32(16, 16); wr16(20, 1); wr16(22, 1); wr32(24, kSr);
    wr32(28, kSr * 2); wr16(32, 2); wr16(34, 16);
    memcpy(&wav[36], "data", 4); wr32(40, static_cast<uint32_t>(kSamples * 2));

    double phase = 0.0;
    for (int i = 0; i < kSamples; ++i) {
        const double t = static_cast<double>(i) / kSr;
        // Alternating 900 Hz / 1200 Hz pulse mimicking the Boeing cavalry charge
        const double freq = (fmod(t, 0.28) < 0.14) ? 1220.0 : 880.0;
        phase += 2.0 * 3.14159265358979323846 * freq / kSr;
        double env = 1.0;
        if (t < 0.02) env = t / 0.02;
        else if (t > 1.02) env = (1.10 - t) / 0.08;
        if (env < 0.0) env = 0.0;
        const double sample = sin(phase) * 0.35 * env;
        const int16_t s16 = static_cast<int16_t>(sample * 32767.0);
        memcpy(&wav[44 + i * 2], &s16, 2);
    }
    PlaySoundA(reinterpret_cast<LPCSTR>(wav.data()), nullptr, SND_MEMORY | SND_SYNC | SND_NODEFAULT);
    return 0;
}

int __cdecl Sound_PlayApDisconnect(void) {
    if (!g_soundInitialized || g_muted || g_noAudioDevice) return 0;
    HANDLE th = CreateThread(nullptr, 0, ap_disconnect_tone_thread, nullptr, 0, nullptr);
    if (th) CloseHandle(th);
    return 1;
}

} // extern "C"
