// Clean-room terrain.dll: FSX .bgl Airport/Runway/Taxiway/Apron parser, airport flattening & Greece topography
#include <windows.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "../src/terrain/fsx_photoreal_bgl.h"

namespace {

constexpr int32_t kTerrainLodCount = 13;
bool g_terrainInitialized = false;

struct FSX_BGLRunway {
    double  latDeg;
    double  lonDeg;
    float   altMeters;
    float   lengthMeters;
    float   widthMeters;
    float   headingDeg;
    uint8_t rwyNumber;
    uint8_t surface;
};

struct FSX_BGLAirport {
    char          icao[8];
    double        latDeg;
    double        lonDeg;
    float         altMeters;
    int32_t       runwayCount;
    FSX_BGLRunway runways[4];
};

struct FSX_BGLTaxiPath {
    double  startLatDeg, startLonDeg;
    double  endLatDeg, endLonDeg;
    float   altMeters;
    float   widthMeters;
    uint8_t surface;
};

struct FSX_BGLApron {
    float   altMeters;
    int32_t vertexCount;
    double  latDeg[128];
    double  lonDeg[128];
    uint8_t surface;
};

struct FSX_BGLParking {
    double latDeg;
    double lonDeg;
    float  altMeters;
    float  headingDeg;
    float  radiusMeters;
};

struct FSX_BGLObject {
    double   latDeg;
    double   lonDeg;
    float    altMeters;
    float    headingDeg;
    float    scale;
    uint16_t typeId;
};

struct FSX_BGLObjectDetail {
    double   latDeg;
    double   lonDeg;
    float    altMeters;
    float    headingDeg;
    float    pitchDeg;
    float    bankDeg;
    float    scale;
    uint16_t typeId;
    uint16_t flags;
    uint8_t  guid[16];
    uint16_t gbShape;
    uint16_t sizeX, sizeZ;
    uint16_t botTex, sizeBotY, texBotX, texBotZ;
    uint16_t winTex, sizeWinY, texWinX, texWinY, texWinZ;
    uint16_t topTex, sizeTopY, texTopX, texTopZ;
    uint16_t roofTex, texRoofX, texRoofZ, sizeRoofY, texRoofY;
    uint16_t gableTex, texGable;
    float    poleHeight;
    float    sockLength;
};

struct MdlBlobEntry {
    std::string filePath;
    std::string texDir;
    uint32_t    offset;
    uint32_t    size;
};

struct GuidKeyHash {
    size_t operator()(const std::string& s) const {
        return std::hash<std::string>()(s);
    }
};

struct FSX_BGLNavaid {
    char    ident[8];
    char    name[32];
    uint8_t type;       // 1=VOR, 2=VORDME, 3=DME, 4=TACAN, 5=VORTAC, 6=ILS, 7=NDB, 8=WAYPOINT
    uint8_t hasDme;
    uint8_t hasGs;
    uint8_t reserved;
    double  latDeg;
    double  lonDeg;
    float   altMeters;
    float   freqKhz;
    float   rangeNm;
    float   magVarDeg;
    float   locHeadingDeg;
    float   locWidthDeg;
    double  gsLatDeg;
    double  gsLonDeg;
    float   gsAltMeters;
    float   gsPitchDeg;
};

struct FSX_BGLComFreq {
    char     airportIcao[8];
    char     name[32];
    uint16_t comType;
    uint16_t reserved;
    float    freqMhz;
};

struct FSX_NavRadioState {
    int   tuned;
    int   hasDme;
    int   hasGs;
    int   toFrom;       // 0=OFF, 1=TO, 2=FROM
    char  ident[8];
    char  name[32];
    float radialDeg;
    float bearingDeg;
    float cdiDeflection;
    float gsDeflection;
    float dmeNm;
};

std::vector<FSX_BGLAirport>       g_airports;
std::vector<FSX_BGLTaxiPath>      g_taxiPaths;
std::vector<FSX_BGLApron>         g_aprons;
std::vector<FSX_BGLParking>       g_parkings;
std::vector<FSX_BGLObject>        g_objects;
std::vector<FSX_BGLObjectDetail>  g_objectsDetail;
std::vector<FSX_BGLNavaid>        g_navaids;
std::vector<FSX_BGLComFreq>       g_comFreqs;
std::unordered_set<std::string>   g_loadedNavBgls;
std::unordered_map<std::string, std::vector<uint8_t>> g_localMdlBytes;
std::string                       g_localMdlTexDir;
std::unordered_map<std::string, MdlBlobEntry> g_globalMdlIndex;
std::string                       g_globalMdlIndexedRoot;
std::unordered_set<std::string>   g_loadedTrqPaths;
bool                              g_baseLcLoaded = false;

void decode_icao(uint32_t val, char out[8]) {
    static const char kChars[] = "  0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    uint32_t v = val >> 5;
    char tmp[6] = {};
    for (int i = 4; i >= 0; --i) {
        tmp[i] = kChars[v % 38];
        v /= 38;
    }
    int start = 0;
    while (start < 5 && tmp[start] == ' ') ++start;
    int len = 5;
    while (len > start && tmp[len - 1] == ' ') --len;
    int j = 0;
    for (int i = start; i < len && j < 7; ++i) {
        out[j++] = tmp[i];
    }
    out[j] = '\0';
}

double bgl_lon_to_deg(int32_t v) {
    return static_cast<double>(v) * (360.0 / (3.0 * static_cast<double>(1 << 28))) - 180.0;
}

double bgl_lat_to_deg(int32_t v) {
    return 90.0 - static_cast<double>(v) * (180.0 / (2.0 * static_cast<double>(1 << 28)));
}

template <typename T>
T read_le(const uint8_t* p) {
    T val;
    memcpy(&val, p, sizeof(T));
    return val;
}

struct CVXFeature {
    double minLat, maxLat, minLon, maxLon;
    std::vector<double> lats;
    std::vector<double> lons;
    std::vector<float>  alts;
    float   zMeters = 0.0f;
    bool    hasZ = false;
};

struct CVXAirportBackground {
    double minLat, maxLat, minLon, maxLon;
    double zMeters = 0.0;
    int32_t flags = 0; // bit 0: Flatten, bit 1: ExcludeAutoGen, bit 2: MaskClassMap
    std::vector<double> lats;
    std::vector<double> lons;
};

struct CVXVectorLine {
    int32_t kind = 0; // 1=Road, 2=Stream, 3=Railroad, 4=Utility
    float   widthMeters = 12.0f;
    char    texName[64] = {};
    double  minLat = 90.0, maxLat = -90.0, minLon = 180.0, maxLon = -180.0;
    std::vector<double> lats;
    std::vector<double> lons;
    std::vector<float>  alts;
};

struct TerrainCfgEntry {
    std::string name;
    std::string tex0;
    float stripWidthMeters = 0.0f;
    int32_t abFlags = 0; // bit 0 Flatten, 1 ExcludeAutoGen, 2 MaskClassMap
    int32_t kind = 0;    // 0=other, 1=road, 2=stream, 3=railroad, 4=utility, 5=water, 6=shoreline, 7=ab
    bool isWater = false;
    bool isShore = false;
};

struct TRQ1Tile {
    uint32_t qid;
    int      level;
    double   lat0, lat1, lon0, lon1;
    uint16_t cols, rows;
    uint8_t  compType;
    float    scale, base;
    int16_t  minOffset;
    std::vector<uint8_t> ptcData;
    std::vector<float>   heights;
    bool     isDecoded;
};

std::vector<CVXFeature>            g_cvxWater;
std::vector<CVXFeature>            g_cvxShorelines;
std::vector<CVXAirportBackground>  g_cvxAirportBgs;
std::vector<CVXVectorLine>         g_cvxVectors;
std::vector<TerrainCfgEntry>       g_terrainCfgList;
std::unordered_map<std::string, size_t> g_terrainCfgByGuid; // 16-byte binary key -> index
std::vector<TRQ1Tile>    g_trq1Tiles;
std::mutex               g_trq1Mutex;
openfsx::terrain::PhotorealDatabase g_photoDb;
std::mutex               g_photoMutex;
struct BglExclusionRect {
    double minLat, maxLat, minLon, maxLon;
    uint32_t flags;
};
std::vector<BglExclusionRect>        g_bglExclusions;
std::unordered_map<std::string, bool> g_loadedRegionFiles;

void qid_to_bounds(uint32_t qid, int& outLevel, double& lat0, double& lat1, double& lon0, double& lon1) {
    int msb = 0;
    uint32_t tmp = qid;
    while (tmp > 1) { tmp >>= 1; ++msb; }
    int L = (msb - 1) / 2;
    if (L < 0) L = 0;
    uint32_t u = 0, v = 0;
    for (int i = 0; i < L; ++i) {
        u |= ((qid >> (2 * i)) & 1u) << i;
        v |= ((qid >> (2 * i + 1)) & 1u) << i;
    }
    double lonW = 480.0 / static_cast<double>(1u << L);
    double latH = 360.0 / static_cast<double>(1u << L);
    lon0 = -180.0 + static_cast<double>(u) * lonW;
    lon1 = lon0 + lonW;
    lat1 = 90.0 - static_cast<double>(v) * latH;
    lat0 = lat1 - latH;
    outLevel = L;
}

uint32_t unpack_bits_le(const uint8_t* buf, size_t bitPos, int nbits) {
    uint32_t val = 0;
    for (int i = 0; i < nbits; ++i) {
        uint32_t b = (buf[(bitPos + i) >> 3] >> ((bitPos + i) & 7)) & 1u;
        val |= (b << i);
    }
    return val;
}

static bool point_in_poly_latlon(const std::vector<double>& lats, const std::vector<double>& lons,
                                 double minLat, double maxLat, double minLon, double maxLon,
                                 double lat, double lon) {
    if (lat < minLat || lat > maxLat || lon < minLon || lon > maxLon) return false;
    bool inside = false;
    size_t n = lats.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        double yi = lats[i], xi = lons[i];
        double yj = lats[j], xj = lons[j];
        if (((yi > lat) != (yj > lat)) &&
            (lon < (xj - xi) * (lat - yi) / ((yj - yi) + 1e-15) + xi)) {
            inside = !inside;
        }
    }
    return inside;
}

bool point_in_cvx_water(double lat, double lon, double* outWaterZ = nullptr, bool* outHasZ = nullptr) {
    for (const auto& poly : g_cvxWater) {
        if (point_in_poly_latlon(poly.lats, poly.lons, poly.minLat, poly.maxLat, poly.minLon, poly.maxLon, lat, lon)) {
            if (outHasZ) *outHasZ = poly.hasZ;
            if (outWaterZ) *outWaterZ = poly.hasZ ? static_cast<double>(poly.zMeters) : 0.0;
            return true;
        }
    }
    return false;
}

static bool point_to_poly_dist_m(const std::vector<double>& lats, const std::vector<double>& lons,
                                 double lat, double lon, double& outDistM) {
    size_t n = lats.size();
    if (n < 2) return false;
    double bestSq = 1e18;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        double ax = (lons[j] - lon) * 87800.0;
        double ay = (lats[j] - lat) * 111130.55;
        double bx = (lons[i] - lon) * 87800.0;
        double by = (lats[i] - lat) * 111130.55;
        double dx = bx - ax, dy = by - ay;
        double lenSq = dx * dx + dy * dy;
        double t = (lenSq > 1e-9) ? (-(ax * dx + ay * dy) / lenSq) : 0.0;
        if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
        double px = ax + t * dx, py = ay + t * dy;
        double dSq = px * px + py * py;
        if (dSq < bestSq) bestSq = dSq;
    }
    outDistM = sqrt(bestSq);
    return true;
}

static bool parse_guid_le_str(const char* s, uint8_t out[16]) {
    if (!s) return false;
    while (*s && (*s == ' ' || *s == '\t' || *s == '{')) ++s;
    uint32_t d1 = 0, d2 = 0, d3 = 0;
    unsigned int b[8] = {};
    if (sscanf_s(s, "%8x-%4x-%4x-%2x%2x-%2x%2x%2x%2x%2x%2x",
                 &d1, &d2, &d3, &b[0], &b[1], &b[2], &b[3], &b[4], &b[5], &b[6], &b[7]) != 11) {
        return false;
    }
    out[0] = static_cast<uint8_t>(d1 & 0xff);
    out[1] = static_cast<uint8_t>((d1 >> 8) & 0xff);
    out[2] = static_cast<uint8_t>((d1 >> 16) & 0xff);
    out[3] = static_cast<uint8_t>((d1 >> 24) & 0xff);
    out[4] = static_cast<uint8_t>(d2 & 0xff);
    out[5] = static_cast<uint8_t>((d2 >> 8) & 0xff);
    out[6] = static_cast<uint8_t>(d3 & 0xff);
    out[7] = static_cast<uint8_t>((d3 >> 8) & 0xff);
    for (int i = 0; i < 8; ++i) out[8 + i] = static_cast<uint8_t>(b[i]);
    return true;
}

static void add_builtin_terrain_cfg_entry(const char* guidStr, const char* name, const char* tex0,
                                          float widthM, int32_t kind, int32_t abFlags,
                                          bool isWater, bool isShore) {
    uint8_t g[16];
    if (!parse_guid_le_str(guidStr, g)) return;
    std::string key(reinterpret_cast<const char*>(g), 16);
    TerrainCfgEntry e;
    e.name = name ? name : "";
    e.tex0 = tex0 ? tex0 : "";
    e.stripWidthMeters = widthM;
    e.kind = kind;
    e.abFlags = abFlags;
    e.isWater = isWater;
    e.isShore = isShore;
    auto it = g_terrainCfgByGuid.find(key);
    if (it == g_terrainCfgByGuid.end()) {
        g_terrainCfgByGuid[key] = g_terrainCfgList.size();
        g_terrainCfgList.push_back(std::move(e));
    }
}

static void ensure_terrain_cfg_loaded(const char* hintPath) {
    static bool s_loadedCfgFile = false;
    static bool s_loadedBuiltins = false;
    if (!s_loadedBuiltins) {
        s_loadedBuiltins = true;
        add_builtin_terrain_cfg_entry("{2D103429-89EB-4CB3-A61E-E188E79C77E7}", "Hydro_Polygons_Generic_Ocean_Perennial", "OCEAN_SEA_LARGE_LAKE", 0.0f, 5, 2, true, false);
        add_builtin_terrain_cfg_entry("{BCD5C182-9C8B-4C57-97BD-272CF492CBFF}", "Hydro_Polygons_Generic_Lake_Perennial", "OCEAN_SEA_LARGE_LAKE", 0.0f, 5, 2, true, false);
        add_builtin_terrain_cfg_entry("{68900A2A-6679-4580-88EA-8BFED4DAC361}", "Shorelines_Generic_Ocean", "", 0.0f, 6, 2, false, true);
        add_builtin_terrain_cfg_entry("{7B3229D8-18ED-4F4D-AE22-12660862ABA1}", "Shorelines_Generic_Lake", "", 0.0f, 6, 2, false, true);
        add_builtin_terrain_cfg_entry("{46BFB3BD-CE68-418E-8112-FEBA17428ACE}", "Airport_Backgrounds_Flatten_MaskClassMap_ExcludeAutoGen", "", 0.0f, 7, 7, false, false);
        add_builtin_terrain_cfg_entry("{18580A63-FC8F-4A02-A622-8A1E073E627B}", "Airport_Backgrounds_Flatten_ExcludeAutoGen", "", 0.0f, 7, 3, false, false);
        add_builtin_terrain_cfg_entry("{5A7F944C-3D79-4E0C-82F5-04844E5DC653}", "Airport_Backgrounds_Flatten_MaskClassMap", "", 0.0f, 7, 5, false, false);
        add_builtin_terrain_cfg_entry("{47D48287-3ADE-4FC5-8BEC-B6B36901E612}", "Airport_Backgrounds_Flatten", "", 0.0f, 7, 1, false, false);
        add_builtin_terrain_cfg_entry("{6C0C6528-5CF1-483A-A586-2C905CF2757E}", "Airport_Backgrounds_ExcludeAutoGen", "", 0.0f, 7, 2, false, false);
        add_builtin_terrain_cfg_entry("{594E70C8-06A5-4E3F-BE6E-4DBF50B49D11}", "Airport_Backgrounds_MaskClassMap_ExcludeAutoGen", "", 0.0f, 7, 6, false, false);
        add_builtin_terrain_cfg_entry("{1F2BAAB1-4132-416E-8F6F-28ABE79CD60B}", "Airport_Backgrounds_MaskClassMap", "", 0.0f, 7, 4, false, false);
    }
    if (s_loadedCfgFile || !hintPath || !*hintPath) return;

    // Try hintPath/terrain.cfg or walk up parents to find terrain.cfg
    char cfgPath[MAX_PATH] = {};
    _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s", hintPath);
    FILE* fp = nullptr;
    for (int up = 0; up < 5; ++up) {
        char tryP[MAX_PATH] = {};
        if (up == 0 && GetFileAttributesA(cfgPath) != INVALID_FILE_ATTRIBUTES &&
            strstr(cfgPath, "terrain.cfg")) {
            _snprintf_s(tryP, sizeof(tryP), _TRUNCATE, "%s", cfgPath);
        } else {
            _snprintf_s(tryP, sizeof(tryP), _TRUNCATE, "%s\\terrain.cfg", cfgPath);
        }
        if (fopen_s(&fp, tryP, "rb") == 0 && fp) break;
        fp = nullptr;
        char* slash = strrchr(cfgPath, '\\');
        if (!slash) slash = strrchr(cfgPath, '/');
        if (!slash) break;
        *slash = '\0';
    }
    if (!fp) return;
    s_loadedCfgFile = true;

    std::string guidStr, nameStr, texturesStr, flatStr, exclStr;
    float stripW = 0.0f;
    auto flushEntry = [&]() {
        uint8_t g[16];
        if (!guidStr.empty() && parse_guid_le_str(guidStr.c_str(), g)) {
            TerrainCfgEntry e;
            e.name = nameStr;
            size_t comma = texturesStr.find(',');
            e.tex0 = (comma == std::string::npos) ? texturesStr : texturesStr.substr(0, comma);
            e.stripWidthMeters = stripW;
            if (_strnicmp(nameStr.c_str(), "Hydro_Polygons_", 15) == 0 &&
                nameStr.find("Non_Perennial") == std::string::npos) {
                e.kind = 5; e.isWater = true;
            } else if (_strnicmp(nameStr.c_str(), "Shorelines_", 11) == 0 &&
                       nameStr.find("Non_Perennial") == std::string::npos) {
                e.kind = 6; e.isShore = true;
            } else if (_strnicmp(nameStr.c_str(), "Airport_Backgrounds_", 20) == 0) {
                e.kind = 7;
                if (_stricmp(flatStr.c_str(), "flat") == 0 || nameStr.find("Flatten") != std::string::npos) e.abFlags |= 1;
                if (_stricmp(exclStr.c_str(), "Yes") == 0 || nameStr.find("ExcludeAutoGen") != std::string::npos) e.abFlags |= 2;
                if (nameStr.find("MaskClassMap") != std::string::npos) e.abFlags |= 4;
            } else if (_strnicmp(nameStr.c_str(), "Roads_", 6) == 0) {
                e.kind = 1;
                if (e.stripWidthMeters <= 0.0f) e.stripWidthMeters = 13.0f;
            } else if (_strnicmp(nameStr.c_str(), "Stream_Lines_", 13) == 0) {
                e.kind = 2;
                if (e.stripWidthMeters <= 0.0f) e.stripWidthMeters = 20.0f;
            } else if (_strnicmp(nameStr.c_str(), "Railroad", 8) == 0) {
                e.kind = 3;
                if (e.stripWidthMeters <= 0.0f) e.stripWidthMeters = 18.3f;
            } else if (_strnicmp(nameStr.c_str(), "Utility_", 8) == 0) {
                e.kind = 4;
                if (e.stripWidthMeters <= 0.0f) e.stripWidthMeters = 40.0f;
            }
            std::string key(reinterpret_cast<const char*>(g), 16);
            size_t idx = g_terrainCfgList.size();
            auto it = g_terrainCfgByGuid.find(key);
            if (it == g_terrainCfgByGuid.end()) {
                g_terrainCfgByGuid[key] = idx;
                g_terrainCfgList.push_back(std::move(e));
            } else {
                g_terrainCfgList[it->second] = std::move(e);
            }
        }
        guidStr.clear(); nameStr.clear(); texturesStr.clear(); flatStr.clear(); exclStr.clear();
        stripW = 0.0f;
    };

    char line[1024];
    while (fgets(line, sizeof(line), fp)) {
        char* s = line;
        while (*s == ' ' || *s == '\t') ++s;
        size_t L = strlen(s);
        while (L > 0 && (s[L - 1] == '\r' || s[L - 1] == '\n' || s[L - 1] == ' ' || s[L - 1] == '\t')) s[--L] = '\0';
        if (*s == '[') {
            flushEntry();
        } else if (strncmp(s, "//", 2) != 0) {
            char* eq = strchr(s, '=');
            if (!eq) continue;
            *eq = '\0';
            char* k = s;
            char* v = eq + 1;
            size_t kl = strlen(k);
            while (kl > 0 && (k[kl - 1] == ' ' || k[kl - 1] == '\t')) k[--kl] = '\0';
            while (*v == ' ' || *v == '\t') ++v;
            if (_stricmp(k, "guid") == 0) guidStr = v;
            else if (_stricmp(k, "Name") == 0) nameStr = v;
            else if (_stricmp(k, "Textures") == 0) texturesStr = v;
            else if (_stricmp(k, "FlattenMode") == 0) flatStr = v;
            else if (_stricmp(k, "ExcludeAutogen") == 0) exclStr = v;
            else if (_stricmp(k, "StripWidthMeters") == 0) stripW = static_cast<float>(atof(v));
        }
    }
    flushEntry();
    fclose(fp);
}

static bool ptc_bpdec(const uint8_t* data, int len, int minBp, int32_t* out, int count, int initKShift) {
    if (!data || len <= 0 || !out || count <= 0) return false;
    memset(out, 0, static_cast<size_t>(count) * sizeof(int32_t));

    struct BS {
        const uint8_t* ptr;
        int len;
        int nbits;
        int32_t bitbuf;
        int pos;
    } bs{data, len, 0, 0, 0};

    uint8_t b0 = data[0];
    bs.pos = 1;
    bs.nbits = 2;
    bs.bitbuf = b0 & 3;
    int hdrBp = static_cast<int>(b0 >> 2);
    int numPlanes = (minBp != 0 && minBp > hdrBp) ? minBp : hdrBp;

    if (bs.nbits < 2 && bs.pos < bs.len) {
        bs.bitbuf = (bs.bitbuf << 8) | bs.ptr[bs.pos++];
        bs.nbits += 8;
    }
    bs.nbits -= 2;
    int skipCnt = (bs.bitbuf >> bs.nbits);
    bs.bitbuf &= (1 << bs.nbits) - 1;
    if (skipCnt != 0) {
        if (bs.nbits < 4 && bs.pos < bs.len) {
            bs.bitbuf = (bs.bitbuf << 8) | bs.ptr[bs.pos++];
            bs.nbits += 8;
        }
        bs.nbits -= 4;
        int skipBits = (bs.bitbuf >> bs.nbits);
        bs.bitbuf &= (1 << bs.nbits) - 1;
        for (int s = 0; s < skipCnt + 1; ++s) {
            int rem = skipBits;
            while (rem >= 8) {
                if (bs.pos < bs.len) {
                    bs.bitbuf &= (1 << bs.nbits) - 1;
                    ++bs.pos;
                }
                rem -= 8;
            }
            if (rem > 0) {
                if (bs.nbits < rem && bs.pos < bs.len) {
                    bs.bitbuf = (bs.bitbuf << 8) | bs.ptr[bs.pos++];
                    bs.nbits += 8;
                }
                bs.nbits -= rem;
                bs.bitbuf &= (1 << bs.nbits) - 1;
            }
        }
        bs.nbits = 0;
        bs.bitbuf = 0;
    }

    auto readBit = [&]() -> int {
        if (bs.nbits == 0) {
            if (bs.pos >= bs.len) {
                bs.nbits = 8;
                return -1;
            }
            bs.bitbuf = bs.ptr[bs.pos++];
            bs.nbits = 8;
        }
        --bs.nbits;
        int bit = bs.bitbuf >> bs.nbits;
        bs.bitbuf &= (1 << bs.nbits) - 1;
        return bit;
    };

    auto readN = [&](int n) -> int {
        int val = 0;
        while (n >= 8) {
            int d = -1;
            if (bs.pos < bs.len) {
                int nb = bs.ptr[bs.pos++];
                d = (bs.bitbuf << (8 - bs.nbits)) | (nb >> bs.nbits);
                bs.bitbuf = nb & ((1 << bs.nbits) - 1);
            }
            val = (val << 8) | d;
            n -= 8;
        }
        if (n > 0) {
            if (bs.nbits < n) {
                if (bs.pos >= bs.len) return -1;
                bs.bitbuf = (bs.bitbuf << 8) | bs.ptr[bs.pos++];
                bs.nbits += 8;
            }
            bs.nbits -= n;
            int b = bs.bitbuf >> bs.nbits;
            bs.bitbuf &= (1 << bs.nbits) - 1;
            val = (val << n) | b;
        }
        return val;
    };

    int topBp = hdrBp - 1;
    int curBp = hdrBp - 1;
    for (int pl = 0; pl < numPlanes && curBp >= 0; ++pl, --curBp) {
        uint32_t curMask = 1u << static_cast<uint32_t>(curBp);
        if (curBp != topBp) {
            for (int i = 0; i < count; ++i) {
                if (static_cast<uint32_t>(out[i]) & 0x40000000u) {
                    if (readBit() != 0) {
                        out[i] = static_cast<int32_t>(static_cast<uint32_t>(out[i]) | curMask);
                    }
                }
            }
        }
        int k = initKShift << 3;
        for (int i = 0; i < count; ++i) {
            if (static_cast<uint32_t>(out[i]) & 0x40000000u) continue;
            int kstep = k >> 3;
            if (kstep == 0) {
                int b = readBit();
                if (b != 0) {
                    int sgn = readBit();
                    uint32_t v = static_cast<uint32_t>(out[i]) | 0x40000000u | curMask;
                    if ((sgn & 0xff) != 0) v |= 0x80000000u;
                    out[i] = static_cast<int32_t>(v);
                    k = (k > 3) ? (k - 3) : 0;
                } else {
                    k = (k + 4 < 0x60) ? (k + 4) : 0x60;
                }
            } else {
                int runLen = 1 << kstep;
                int zflag = readBit();
                if (zflag == 0) {
                    while (runLen > 0 && i < count) {
                        if ((static_cast<uint32_t>(out[i]) & 0x40000000u) == 0u) --runLen;
                        ++i;
                    }
                    --i;
                    k = (k + 5 < 0x60) ? (k + 5) : 0x60;
                } else {
                    int sgn = readBit();
                    int skipN = readN(kstep);
                    while (skipN > 0 && i < count) {
                        if ((static_cast<uint32_t>(out[i]) & 0x40000000u) == 0u) --skipN;
                        ++i;
                    }
                    if (i < count) {
                        while (i < count && (static_cast<uint32_t>(out[i]) & 0x40000000u)) ++i;
                        if (i < count) {
                            uint32_t v = static_cast<uint32_t>(out[i]) | 0x40000000u | curMask;
                            if ((sgn & 0xff) != 0) v |= 0x80000000u;
                            out[i] = static_cast<int32_t>(v);
                            k = (k > 6) ? (k - 6) : 0;
                        }
                    }
                }
            }
        }
        bs.nbits = 0;
        bs.bitbuf = 0;
    }

    for (int i = 0; i < count; ++i) {
        uint32_t v = static_cast<uint32_t>(out[i]);
        if (v != 0) {
            bool neg = (v & 0x80000000u) != 0;
            int32_t mag = static_cast<int32_t>(v & 0x3fffffffu);
            out[i] = neg ? -mag : mag;
        }
    }
    return true;
}

// ── Real FSX TRQ1 PTC+MSHM (RLGR + 4x4 Integer PCT) Decompressor ──
namespace ptc {

int rlgr_decode(const uint8_t* src, int srcLen, int32_t* dst, int maxOut, int param6) {
    if (srcLen <= 0 || maxOut <= 0) return 0;
    int v = param6 + 1;
    int uVar8 = 0, uVar5 = 0;
    if (v < 3) {
        uVar8 = 1;
        uVar5 = 2;
    } else {
        while (v > 1) { v >>= 1; ++uVar5; }
    }
    int p1_2 = uVar8;
    int p1_3 = uVar8 * 8;
    int p1_4 = uVar5;
    int p1_5 = uVar5 * 8;

    int pos = 0;
    int bitcnt = 0;
    uint32_t bitbuf = 0;

    auto get_bit = [&]() -> int {
        if (bitcnt == 0) {
            if (pos >= srcLen) return -1;
            bitbuf = src[pos++];
            bitcnt = 8;
        }
        --bitcnt;
        int b = static_cast<int>((bitbuf >> bitcnt) & 1u);
        bitbuf &= (1u << bitcnt) - 1u;
        return b;
    };

    auto get_bits = [&](int n) -> int32_t {
        uint32_t val = 0;
        uint32_t acc = 0;
        if (n >= 8) {
            int cnt = n >> 3;
            n -= cnt * 8;
            while (cnt-- > 0) {
                if (pos < srcLen) {
                    uint32_t b = src[pos++];
                    uint32_t prev = bitbuf;
                    bitbuf = b & ((1u << bitcnt) - 1u);
                    val = (prev << (8 - bitcnt)) | (b >> bitcnt);
                } else {
                    val = 0xffffffffu;
                }
                val = (acc << 8) | val;
                acc = val;
            }
        }
        if (n > 0) {
            if (bitcnt < n) {
                if (pos >= srcLen) return -1;
                bitbuf = (bitbuf << 8) | src[pos++];
                bitcnt += 8;
            }
            bitcnt -= n;
            uint32_t prev = bitbuf;
            bitbuf = prev & ((1u << bitcnt) - 1u);
            val = (val << n) | (prev >> bitcnt);
        }
        return static_cast<int32_t>(val);
    };

    auto read_unary_ones = [&]() -> int {
        int cnt = 0;
        while (get_bit() == 1) ++cnt;
        return cnt;
    };

    int outIdx = 0;
    while (outIdx < maxOut) {
        if (p1_2 == 0) {
            p1_4 = p1_5 >> 3;
            int ones = read_unary_ones();
            int32_t rem = (p1_4 > 0) ? get_bits(p1_4) : 0;
            uint32_t uval = static_cast<uint32_t>((ones << p1_4) + rem);
            if (ones != 1) {
                if (ones == 0) { p1_5 -= 2; if (p1_5 < 0) p1_5 = 0; }
                else { p1_5 += ones; if (p1_5 > 0x78) p1_5 = 0x78; }
            }
            int32_t mag = static_cast<int32_t>((uval + 1u) >> 1);
            if (mag == 0) { p1_3 += 3; if (p1_3 > 0x78) p1_3 = 0x78; }
            else { p1_3 -= 3; if (p1_3 < 0) p1_3 = 0; }
            p1_2 = p1_3 >> 3;
            if (uval & 1u) mag = -mag;
            dst[outIdx++] = mag;
        } else {
            int runMax = 1 << p1_2;
            if (get_bit() == 0) {
                for (int i = 0; i < runMax && outIdx < maxOut; ++i) dst[outIdx++] = 0;
                if (outIdx >= maxOut) break;
                p1_3 += 4;
                if (p1_3 > 0x78) p1_3 = 0x78;
                p1_2 = p1_3 >> 3;
                continue;
            }
            int32_t zrun = get_bits(p1_2);
            int sign = get_bit();
            p1_4 = p1_5 >> 3;
            int ones = read_unary_ones();
            int32_t rem = (p1_4 > 0) ? get_bits(p1_4) : 0;
            int32_t mag = (ones << p1_4) + rem;
            if (ones != 1) {
                if (ones == 0) { p1_5 -= 2; if (p1_5 < 0) p1_5 = 0; }
                else { p1_5 += ones; if (p1_5 > 0x78) p1_5 = 0x78; }
            }
            while (zrun > 0) {
                if (outIdx >= maxOut) return pos;
                dst[outIdx++] = 0;
                --zrun;
            }
            if (outIdx >= maxOut) break;
            dst[outIdx++] = (sign == 0) ? (mag + 1) : -(mag + 1);
            p1_3 -= 6;
            if (p1_3 < 0) p1_3 = 0;
            p1_2 = p1_3 >> 3;
        }
    }
    return pos;
}

inline void inv_pct4x4_s1(int32_t a[16]) {
    int32_t t;
    t = a[1];  a[1]  = a[2];  a[2]  = t;
    t = a[4];  a[4]  = a[8];  a[8]  = t;
    t = a[7];  a[7]  = a[11]; a[11] = t;
    t = a[5];  a[5]  = a[10]; a[10] = t;
    t = a[6];  a[6]  = a[9];  a[9]  = t;
    t = a[13]; a[13] = a[14]; a[14] = t;

    a[4] -= a[5];
    a[0] += a[1];
    int32_t t1 = (a[0] - a[4]) >> 1;
    int32_t t2 = t1 - a[1];
    t1 = t1 - a[5];
    a[5] = t2;
    a[1] = a[4] + t2;
    a[4] = t1;
    a[0] -= t1;

    t2 = ((a[6] + 1) >> 1) + a[7];
    t1 = a[2] - ((a[3] + 1) >> 1);
    a[2] = a[6] - ((t2 * 5 + 2) >> 2);
    int32_t t3 = ((t1 * 5 + 2) >> 2) + a[3];
    a[7] = t3;
    a[3] = (a[7] >> 1) + ((a[2] + 1) >> 1) + t2;
    a[6] = (t1 - ((t3 + 1) >> 1)) - (a[2] >> 1);
    a[7] -= a[3];
    a[2] += a[6];

    t2 = ((a[9] + 1) >> 1) + a[13];
    t1 = a[8] - ((a[12] + 1) >> 1);
    a[8] = a[9] - ((t2 * 5 + 2) >> 2);
    t3 = ((t1 * 5 + 2) >> 2) + a[12];
    a[13] = t3;
    a[12] = (a[13] >> 1) + ((a[8] + 1) >> 1) + t2;
    a[9] = (t1 - ((t3 + 1) >> 1)) - (a[8] >> 1);
    a[13] -= a[12];
    a[8] += a[9];

    int32_t v1 = a[15];
    t2 = (a[10] - v1) >> 1;
    a[15] += t2;
    t2 -= (a[11] + a[14]);
    a[11] -= ((a[11] + a[14]) >> 1);
    a[14] = t2;
    t2 -= (a[10] - v1);
    a[10] = t2;
    a[14] -= (t2 >> 1);
    a[11] += (a[14] >> 1);
    a[14] -= a[11];
    a[15] -= (a[10] >> 1);
    a[10] += a[15];

    auto butterfly = [&](int i0, int i1, int i2, int i3) {
        a[i2] -= a[i3];
        a[i0] += a[i1];
        int32_t x1 = (a[i0] - a[i2]) >> 1;
        int32_t x2 = x1 - a[i1];
        x1 = x1 - a[i3];
        a[i3] = x2;
        a[i1] = a[i2] + x2;
        a[i2] = x1;
        a[i0] -= x1;
    };
    butterfly(0, 3, 12, 15);
    butterfly(1, 2, 13, 14);
    butterfly(4, 7, 8, 11);
    butterfly(5, 6, 9, 10);
}

inline void inv_pct4x4_s2(int32_t a[16]) {
    auto fwd = [&](int i0, int i1, int i2, int i3) {
        a[i0] += a[i2];
        a[i1] -= a[i3];
        int32_t t1 = (a[i0] - a[i1]) >> 1;
        int32_t t2 = t1 - a[i2];
        a[i2] = a[i1] + t2;
        t1 = t1 - a[i3];
        a[i1] = t1;
        a[i0] -= t1;
        a[i3] = t2;
    };
    fwd(0, 3, 12, 15);
    fwd(1, 2, 13, 14);
    fwd(4, 7, 8, 11);
    fwd(5, 6, 9, 10);

    for (int i = 0; i < 4; ++i) {
        a[12 + i] -= (a[8 + i] + 1) >> 1;
        a[8 + i]  -= (a[12 + i] * 3 + 2) >> 2;
        a[12 + i] += (a[8 + i] + 1) >> 1;
        a[8 + i] >>= 1;
    }
    for (int i = 0; i < 16; i += 4) {
        a[i + 3] -= (a[i + 2] + 1) >> 1;
        a[i + 2] -= (a[i + 3] * 3 + 2) >> 2;
        a[i + 3] += (a[i + 2] + 1) >> 1;
        a[i + 2] >>= 1;
    }

    auto rev = [&](int i0, int i1, int i2, int i3) {
        a[i2] -= a[i3];
        a[i0] += a[i1];
        int32_t t1 = (a[i0] - a[i2]) >> 1;
        int32_t t2 = t1 - a[i1];
        t1 = t1 - a[i3];
        a[i3] = t2;
        a[i1] = a[i2] + t2;
        a[i2] = t1;
        a[i0] -= t1;
    };
    rev(0, 3, 12, 15);
    rev(1, 2, 13, 14);
    rev(4, 7, 8, 11);
    rev(5, 6, 9, 10);
}

inline void overlap4(int32_t& v0, int32_t& v1, int32_t& v2, int32_t& v3) {
    int32_t o3 = v3, o2 = v2;
    v3 = v0 - o3;
    v0 -= (v0 - o3) >> 1;
    v2 = v1 - o2;
    v1 -= (v1 - o2) >> 1;
    v3 -= (v2 + 1) >> 1;
    v2 -= (v3 * 3 + 2) >> 2;
    v3 += (v2 + 1) >> 1;
    v2 >>= 1;
    v1 += v2 >> 1;
    v2 = v1 - v2;
    v0 += v3 >> 1;
    v3 = v0 - v3;
}

void reorder_strip(const int32_t* src, int32_t* out) {
    static const uint8_t kTbl1154[16] = {
        0x00,0x04,0x44,0x40, 0x80,0xc0,0xc4,0x84, 0x88,0xc8,0xcc,0x8c, 0x4c,0x48,0x08,0x0c
    };
    static const uint8_t kTbl1164[16] = {
        0x04,0x44,0x40,0x80, 0x84,0x48,0x08,0x0c, 0x4c,0x88,0xc4,0xc0, 0xc8,0xcc,0x8c,0x00
    };
    const int w = 256;
    const int iVar1 = w >> 4;
    int idx8 = 0;
    for (int i = 0; i < w; i += 16) out[i] = src[idx8++];
    const int32_t* p8 = src + w;
    const int32_t* p5 = src + w * 4;
    const int32_t* p4 = src + w * 8;
    const int32_t* p7 = src + w * 13;

    for (int off18 = 0; off18 < w; off18 += 16) {
        int pi2 = idx8++;
        for (int lc = 0; lc < 15; lc += 5) {
            for (int k = 0; k < 5; ++k) {
                uint8_t b = kTbl1164[lc + k];
                out[(b & 0xf) + (b >> 4) * w + off18] = src[pi2];
                pi2 += iVar1;
            }
            pi2 += iVar1;
        }
        for (int lc = 0; lc < 16; lc += 4) {
            auto put15 = [&](uint8_t b, int s8, int s5, int s4, int s7) {
                int32_t* o = out + 1 + (b & 0xf) + (b >> 4) * w + off18;
                o[0]         = p8[s8];     o[1]         = p5[s5];     o[2]         = p4[s4];
                o[w - 1]     = p8[s8 + 1]; o[w]         = p8[s8 + 2]; o[w + 1]     = p5[s5 + 1]; o[w + 2]     = p4[s4 + 1];
                o[2 * w - 1] = p5[s5 + 2]; o[2 * w]     = p5[s5 + 3]; o[2 * w + 1] = p4[s4 + 2]; o[2 * w + 2] = p7[s7];
                o[3 * w - 1] = p4[s4 + 3]; o[3 * w]     = p4[s4 + 4]; o[3 * w + 1] = p7[s7 + 1]; o[3 * w + 2] = p7[s7 + 2];
            };
            put15(kTbl1154[lc],     0,  0,  0, 0);
            put15(kTbl1154[lc + 1], 3,  4,  5, 3);
            put15(kTbl1154[lc + 2], 6,  8, 10, 6);
            put15(kTbl1154[lc + 3], 9, 12, 15, 9);
            p8 += 12; p5 += 16; p4 += 20; p7 += 12;
        }
    }
}

bool decode_ptc_mshm(const uint8_t* buf, size_t len, float scale, float base, int16_t minOffset, std::vector<float>& outHeights) {
    if (len < 0x80 || memcmp(buf, "PTC+MSHM", 8) != 0) return false;
    uint32_t nstrips = read_le<uint32_t>(buf + 0x14);
    size_t off = 0x28 + static_cast<size_t>(nstrips) * 4;
    if (off + 0x4c > len) return false;
    const uint8_t* sub = buf + off;
    uint32_t f30 = read_le<uint32_t>(sub + (0x30 - 0x28));
    uint16_t f3e = read_le<uint16_t>(sub + (0x3e - 0x28));
    int32_t  q0  = read_le<int32_t>(sub + (0x40 - 0x28));
    int32_t  h   = read_le<int32_t>(sub + (0x48 - 0x28));
    int32_t  w   = read_le<int32_t>(sub + (0x4c - 0x28));
    uint16_t f5a = read_le<uint16_t>(sub + (0x5a - 0x28));
    uint16_t f5c = read_le<uint16_t>(sub + (0x5c - 0x28));
    if (f30 != 16 || (f3e & 3) != 1 || f5c != 1 || w != 256 || h != 256) return false;

    size_t metaOff = off + 0x4c;
    if (metaOff + 5 <= len && memcmp(buf + metaOff, "\xffMETA", 5) == 0) metaOff += 5;
    if (metaOff + 64 > len) return false;
    uint32_t stripSizes[16];
    for (int i = 0; i < 16; ++i) stripSizes[i] = read_le<uint32_t>(buf + metaOff + i * 4);
    size_t stripOff = metaOff + 64;

    int32_t p6_dc = 0x4e20000 >> ((0x18u - f5a) & 0x1f);
    int32_t p6_ac = 0x5f0000 >> ((0x18u - f5a) & 0x1f);
    if (q0 != 0) {
        int32_t div = (q0 >> 3) + 1;
        p6_dc = p6_dc / div + 1;
        p6_ac = p6_ac / div + 1;
    }

    std::vector<int32_t> ring(32 * 256, 0);
    std::vector<int32_t> dst(4096, 0);
    auto rowPtr = [&](int r) -> int32_t* { return &ring[(r & 31) * 256]; };

    auto read_strip = [&](int si, int dstBaseRow) -> bool {
        size_t sOff = stripOff;
        for (int i = 0; i < si; ++i) sOff += stripSizes[i];
        uint32_t sSz = stripSizes[si];
        if (sOff + sSz > len) return false;
        std::fill(dst.begin(), dst.end(), 0);
        if (sSz > 0) {
            const uint8_t* s = buf + sOff;
            int p = 0, nCoeff = 0;
            if ((s[0] & 1) == 0) { nCoeff = static_cast<int>(s[0]) * 4; p = 1; }
            else if (sSz >= 2) { nCoeff = static_cast<int>(read_le<uint16_t>(s) & 0xfffe) * 4; p = 2; }
            if (nCoeff > 4096) nCoeff = 4096;
            if (nCoeff > 0 && static_cast<int>(sSz) > p) {
                if (nCoeff <= 256) {
                    rlgr_decode(s + p, static_cast<int>(sSz) - p, dst.data(), nCoeff, p6_dc);
                } else {
                    int used = rlgr_decode(s + p, static_cast<int>(sSz) - p, dst.data(), 256, p6_dc);
                    if (p + used < static_cast<int>(sSz)) {
                        rlgr_decode(s + p + used, static_cast<int>(sSz) - p - used, dst.data() + 256, nCoeff - 256, p6_ac);
                    }
                }
            }
            int dcCnt = (nCoeff < 16) ? nCoeff : 16;
            for (int i = 1; i < dcCnt; ++i) dst[i] += dst[i - 1];
            if (q0 != 0) {
                for (int i = 0; i < nCoeff; ++i) dst[i] *= q0;
            }
        }
        reorder_strip(dst.data(), rowPtr(dstBaseRow));
        return true;
    };

    auto do_pct_s1 = [&](int r0, int r1, int r2, int r3, int c, int stride) {
        int32_t* p[4] = { rowPtr(r0), rowPtr(r1), rowPtr(r2), rowPtr(r3) };
        int32_t a[16];
        for (int r = 0; r < 4; ++r)
            for (int k = 0; k < 4; ++k) a[r * 4 + k] = p[r][c + k * stride];
        inv_pct4x4_s1(a);
        for (int r = 0; r < 4; ++r)
            for (int k = 0; k < 4; ++k) p[r][c + k * stride] = a[r * 4 + k];
    };

    auto do_pct_s2 = [&](int r0, int r1, int r2, int r3, int c, int stride) {
        int32_t* p[4] = { rowPtr(r0), rowPtr(r1), rowPtr(r2), rowPtr(r3) };
        int32_t a[16];
        for (int r = 0; r < 4; ++r)
            for (int k = 0; k < 4; ++k) a[r * 4 + k] = p[r][c + k * stride];
        inv_pct4x4_s2(a);
        for (int r = 0; r < 4; ++r)
            for (int k = 0; k < 4; ++k) p[r][c + k * stride] = a[r * 4 + k];
    };

    auto do_top = [&](int baseRow) {
        do_pct_s1(baseRow, baseRow + 4, baseRow + 8, baseRow + 12, 0, 4);
        for (int c = 16; c < 256; c += 16) {
            do_pct_s1(baseRow, baseRow + 4, baseRow + 8, baseRow + 12, c, 4);
            int32_t* p0 = rowPtr(baseRow);
            int32_t* p1 = rowPtr(baseRow + 4);
            overlap4(p0[c - 8], p0[c - 4], p0[c], p0[c + 4]);
            overlap4(p1[c - 8], p1[c - 4], p1[c], p1[c + 4]);
        }
        do_pct_s1(baseRow, baseRow + 1, baseRow + 2, baseRow + 3, 0, 1);
        for (int c = 4; c < 256; c += 4) {
            do_pct_s1(baseRow, baseRow + 1, baseRow + 2, baseRow + 3, c, 1);
            int32_t* p0 = rowPtr(baseRow);
            int32_t* p1 = rowPtr(baseRow + 1);
            overlap4(p0[c - 2], p0[c - 1], p0[c], p0[c + 1]);
            overlap4(p1[c - 2], p1[c - 1], p1[c], p1[c + 1]);
        }
    };

    auto do_vert16 = [&](int prevBase, int curBase, bool isLast) {
        int rp0 = prevBase + 8, rp1 = prevBase + 12, rc0 = curBase, rc1 = curBase + 4, rc2 = curBase + 8, rc3 = curBase + 12;
        do_pct_s1(rc0, rc1, rc2, rc3, 0, 4);
        overlap4(rowPtr(rp0)[0], rowPtr(rp1)[0], rowPtr(rc0)[0], rowPtr(rc1)[0]);
        overlap4(rowPtr(rp0)[4], rowPtr(rp1)[4], rowPtr(rc0)[4], rowPtr(rc1)[4]);
        for (int c = 16; c < 256; c += 16) {
            do_pct_s1(rc0, rc1, rc2, rc3, c, 4);
            do_pct_s2(rp0, rp1, rc0, rc1, c - 8, 4);
            if (!isLast) {
                int32_t* p2 = rowPtr(rc2);
                int32_t* p3 = rowPtr(rc3);
                overlap4(p2[c - 8], p2[c - 4], p2[c], p2[c + 4]);
                overlap4(p3[c - 8], p3[c - 4], p3[c], p3[c + 4]);
            }
        }
        overlap4(rowPtr(rp0)[248], rowPtr(rp1)[248], rowPtr(rc0)[248], rowPtr(rc1)[248]);
        overlap4(rowPtr(rp0)[252], rowPtr(rp1)[252], rowPtr(rc0)[252], rowPtr(rc1)[252]);
    };

    auto do_row4 = [&](int baseRow, int rOff, bool isLast4) {
        int rp0 = baseRow + rOff, rp1 = baseRow + rOff + 1;
        int r0 = baseRow + rOff + 2, r1 = baseRow + rOff + 3, r2 = baseRow + rOff + 4, r3 = baseRow + rOff + 5;
        do_pct_s1(r0, r1, r2, r3, 0, 1);
        overlap4(rowPtr(rp0)[0], rowPtr(rp1)[0], rowPtr(r0)[0], rowPtr(r1)[0]);
        overlap4(rowPtr(rp0)[1], rowPtr(rp1)[1], rowPtr(r0)[1], rowPtr(r1)[1]);
        for (int c = 4; c < 256; c += 4) {
            do_pct_s1(r0, r1, r2, r3, c, 1);
            do_pct_s2(rp0, rp1, r0, r1, c - 2, 1);
            if (!isLast4) {
                int32_t* p2 = rowPtr(r2);
                int32_t* p3 = rowPtr(r3);
                overlap4(p2[c - 2], p2[c - 1], p2[c], p2[c + 1]);
                overlap4(p3[c - 2], p3[c - 1], p3[c], p3[c + 1]);
            }
        }
        overlap4(rowPtr(rp0)[254], rowPtr(rp1)[254], rowPtr(r0)[254], rowPtr(r1)[254]);
        overlap4(rowPtr(rp0)[255], rowPtr(rp1)[255], rowPtr(r0)[255], rowPtr(r1)[255]);
    };

    outHeights.resize(256 * 256);
    int ringBase = 0, l140 = 16, l11c = 0, l118 = 2;
    for (int row = 0; row < 256; ++row) {
        if (row == 0) {
            if (!read_strip(l11c++, 16)) return false;
            do_top(16);
        }
        if (l140 == 16) {
            ringBase = (ringBase + 16) & 31;
            l140 = 0;
            if (row != 240) {
                int nextBase = (ringBase + 16) & 31;
                if (!read_strip(l11c++, nextBase)) return false;
                do_vert16(ringBase, nextBase, row == 224);
            }
        }
        if (l118 == 4 && row != 254) {
            do_row4(ringBase, l140, row == 250);
            l118 = 0;
        }
        const int32_t* r = rowPtr(ringBase + l140);
        float* dstRow = &outHeights[row * 256];
        for (int c = 0; c < 256; ++c) {
            int32_t v = (r[c] + 4) >> 3;
            if (v < -32768) v = -32768;
            if (v > 32767) v = 32767;
            double rawU16 = static_cast<double>(v + 32768);
            dstRow[c] = static_cast<float>(base + scale * (rawU16 - static_cast<double>(minOffset)));
        }
        ++l118;
        ++l140;
    }
    return true;
}

} // namespace ptc

bool sample_trq1_elevation(double latDeg, double lonDeg, double& outAlt) {
    TRQ1Tile* best = nullptr;
    int bestLevel = -1;
    for (auto& t : g_trq1Tiles) {
        if (t.compType != 10) continue;
        if (!t.isDecoded && t.ptcData.empty()) continue;
        if (latDeg < t.lat0 || latDeg > t.lat1 || lonDeg < t.lon0 || lonDeg > t.lon1) continue;
        if (t.level > bestLevel) {
            bestLevel = t.level;
            best = &t;
        }
    }
    if (!best) return false;

    std::lock_guard<std::mutex> lock(g_trq1Mutex);
    if (!best->isDecoded) {
        best->isDecoded = true;
        if (!ptc::decode_ptc_mshm(best->ptcData.data(), best->ptcData.size(),
                                  best->scale, best->base, best->minOffset, best->heights)) {
            best->heights.clear();
        }
        best->ptcData.clear();
        best->ptcData.shrink_to_fit();
    }
    if (best->heights.size() != 256 * 256) return false;

    double u = (lonDeg - best->lon0) / (best->lon1 - best->lon0) * 255.0;
    double v = (best->lat1 - latDeg) / (best->lat1 - best->lat0) * 255.0;
    if (u < 0.0) u = 0.0; else if (u > 255.0) u = 255.0;
    if (v < 0.0) v = 0.0; else if (v > 255.0) v = 255.0;

    int c0 = static_cast<int>(u);
    int r0 = static_cast<int>(v);
    int c1 = (c0 < 255) ? (c0 + 1) : 255;
    int r1 = (r0 < 255) ? (r0 + 1) : 255;
    double fu = u - c0;
    double fv = v - r0;

    double h00 = best->heights[r0 * 256 + c0];
    double h10 = best->heights[r0 * 256 + c1];
    double h01 = best->heights[r1 * 256 + c0];
    double h11 = best->heights[r1 * 256 + c1];

    double h0 = h00 + (h10 - h00) * fu;
    double h1 = h01 + (h11 - h01) * fu;
    outAlt = h0 + (h1 - h0) * fv;
    return true;
}

double greece_base_elevation(double latDeg, double lonDeg) {
    // Peloponnese plains/mountains + Ionian Sea + Zakynthos island
    if (latDeg >= 37.0 && latDeg <= 38.6 && lonDeg >= 20.2 && lonDeg <= 22.2) {
        // Zakynthos island (~20.65E..20.99E, 37.64N..37.94N)
        double zDx = (lonDeg - 20.82) / 0.14;
        double zDy = (latDeg - 37.79) / 0.13;
        double zR2 = zDx * zDx + zDy * zDy;
        if (zR2 < 1.0) {
            double hills = 380.0 * (1.0 - zR2) * (0.55 + 0.45 * sin(latDeg * 35.0) * cos(lonDeg * 35.0));
            return (hills > 3.0) ? hills : 3.0;
        }
        // Peloponnese coastline (~21.22E near Andravida) + eastern Erymanthos mountains
        double coastLon = 21.21 + 0.03 * sin(latDeg * 14.0);
        if (lonDeg < coastLon) {
            return 0.0; // Ionian Sea
        }
        double inland = lonDeg - coastLon;
        double plain = inland * 120.0;
        double mtns = (inland > 0.12) ? (inland - 0.12) * 2600.0 * (0.6 + 0.4 * sin(latDeg * 25.0) * cos(lonDeg * 25.0)) : 0.0;
        return plain + mtns;
    }
    const double ridge = 120.0 * sin(latDeg * 0.5) * cos(lonDeg * 0.5);
    return (ridge > 0.0) ? ridge : 0.0;
}

} // namespace

extern "C" {

void __cdecl Terrain_Init(void) {
    g_terrainInitialized = true;
}

void __cdecl Terrain_Deinit(void) {
    g_terrainInitialized = false;
    g_airports.clear();
    g_taxiPaths.clear();
    g_aprons.clear();
    g_parkings.clear();
    g_objects.clear();
    g_cvxWater.clear();
    g_cvxShorelines.clear();
    g_cvxAirportBgs.clear();
    g_cvxVectors.clear();
    g_loadedTrqPaths.clear();
    g_loadedRegionFiles.clear();
    g_bglExclusions.clear();
    g_baseLcLoaded = false;
    g_trq1Tiles.clear();
    {
        std::lock_guard<std::mutex> lock(g_photoMutex);
        g_photoDb.clear();
    }
}

// Ordinal 10: Elevation with real CVX airport flatten polygons + CVX water + TRQ1 DEM
int __cdecl Terrain_GetElevation(double latDeg, double lonDeg, double* outAltMeters) {
    if (!g_terrainInitialized || !outAltMeters) return -1;

    // 1. Real CVX Airport_Backgrounds_Flatten polygons take highest priority
    bool hasCvxFlatten = false;
    for (const auto& ab : g_cvxAirportBgs) {
        if ((ab.flags & 1) == 0 || ab.lats.size() < 3) continue;
        hasCvxFlatten = true;
        if (point_in_poly_latlon(ab.lats, ab.lons, ab.minLat, ab.maxLat, ab.minLon, ab.maxLon, latDeg, lonDeg)) {
            *outAltMeters = ab.zMeters;
            return 0;
        }
    }
    // Also flatten terrain mesh vertices within ~320m of any airport runway so coarse terrain triangles never poke through runways/taxiways
    for (const auto& ap : g_airports) {
        double dLat = (latDeg - ap.latDeg) * 111130.55;
        double dLon = (lonDeg - ap.lonDeg) * 111130.55 * cos(ap.latDeg * 0.017453292519943295);
        if (dLat * dLat + dLon * dLon > 4500.0 * 4500.0) continue;
        for (int r = 0; r < ap.runwayCount; ++r) {
            double rLat = (latDeg - ap.runways[r].latDeg) * 111130.55;
            double rLon = (lonDeg - ap.runways[r].lonDeg) * 111130.55 * cos(ap.runways[r].latDeg * 0.017453292519943295);
            double rad = ap.runways[r].headingDeg * 0.017453292519943295;
            double fx = sin(rad), fz = cos(rad);
            double rx = cos(rad), rz = -sin(rad);
            double along = fabs(rLon * fx + rLat * fz);
            double across = fabs(rLon * rx + rLat * rz);
            if (along <= ap.runways[r].lengthMeters * 0.5 + 750.0 &&
                across <= ap.runways[r].widthMeters * 0.5 + 750.0) {
                *outAltMeters = ap.runways[r].altMeters;
                return 0;
            }
        }
        if (dLat * dLat + dLon * dLon <= 850.0 * 850.0) {
            *outAltMeters = ap.altMeters;
            return 0;
        }
    }

    double baseAlt = 0.0;
    if (!sample_trq1_elevation(latDeg, lonDeg, baseAlt)) {
        baseAlt = greece_base_elevation(latDeg, lonDeg);
    }

    // 2. Real CVX water polygon check (Ocean sea-level 0.0m, Inland lakes/rivers at polygon Z or draped on DEM)
    double waterAlt = 0.0;
    bool waterHasZ = false;
    if (!g_cvxWater.empty() && point_in_cvx_water(latDeg, lonDeg, &waterAlt, &waterHasZ)) {
        if (waterHasZ && waterAlt > 1.0) {
            *outAltMeters = waterAlt;
            return 0;
        }
        // Only clamp to sea level (0.0m) near the coast; never carve 100m canyons into inland rivers lacking explicit Z
        if (baseAlt <= 15.0) {
            *outAltMeters = 0.0;
            return 0;
        }
        *outAltMeters = baseAlt;
        return 0;
    }

    if (!g_cvxWater.empty() && baseAlt < 2.0) {
        baseAlt = 2.0;
    }

    if (hasCvxFlatten) {
        // Smooth 300m transition skirt outside real Airport_Backgrounds polygons
        for (const auto& ab : g_cvxAirportBgs) {
            if ((ab.flags & 1) == 0 || ab.lats.size() < 3) continue;
            if (latDeg < ab.minLat - 0.005 || latDeg > ab.maxLat + 0.005 ||
                lonDeg < ab.minLon - 0.006 || lonDeg > ab.maxLon + 0.006) continue;
            double distM = 1e9;
            if (point_to_poly_dist_m(ab.lats, ab.lons, latDeg, lonDeg, distM) && distM < 750.0) {
                double t = distM / 750.0;
                double s = t * t * (3.0 - 2.0 * t);
                baseAlt = ab.zMeters * (1.0 - s) + baseAlt * s;
            }
        }
    } else {
        for (const auto& ap : g_airports) {
            double dLat = (latDeg - ap.latDeg) * 111130.55;
            double dLon = (lonDeg - ap.lonDeg) * 87800.0;
            double dist = sqrt(dLat * dLat + dLon * dLon);
            const double flatR = 2400.0;
            const double blendR = 4200.0;
            if (dist > flatR && dist < blendR) {
                double t = (dist - flatR) / (blendR - flatR);
                double s = t * t * (3.0 - 2.0 * t);
                baseAlt = ap.altMeters * (1.0 - s) + baseAlt * s;
            }
        }
    }
    *outAltMeters = baseAlt;
    return 0;
}

int __cdecl Terrain_GetSurfaceType(double latDeg, double lonDeg, int32_t* outSurfaceType) {
    if (!g_terrainInitialized || !outSurfaceType) return -1;
    double alt = 0.0;
    Terrain_GetElevation(latDeg, lonDeg, &alt);
    *outSurfaceType = (alt > 0.5) ? 1 : 0;
    return 0;
}

int32_t __cdecl Terrain_GetLODCount(void) {
    return g_terrainInitialized ? kTerrainLodCount : 0;
}

// Ordinal 23: Parse FSX APX*.bgl for Airports (0x3c), Runways (0x04), Taxiways (0x1a/0x1c), Aprons (0x37)
int __cdecl Terrain_LoadBGLAirports(const char* bglPath) {
    if (!g_terrainInitialized || !bglPath) return -1;
    FILE* f = fopen(bglPath, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize < 56) { fclose(f); return -1; }

    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);

    uint16_t magic = read_le<uint16_t>(&data[0]);
    uint16_t ver   = read_le<uint16_t>(&data[2]);
    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCt = read_le<uint32_t>(&data[0x14]);
    if (magic != 0x0201 || ver != 0x1992 || hdrSz + secCt * 20 > data.size()) return -1;

    g_airports.clear();
    g_taxiPaths.clear();
    g_aprons.clear();
    g_parkings.clear();

    for (uint32_t i = 0; i < secCt; ++i) {
        const size_t sh = hdrSz + i * 20;
        uint32_t secType  = read_le<uint32_t>(&data[sh]);
        uint32_t subCount = read_le<uint32_t>(&data[sh + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sh + 12]);
        if (secType == 0x03) {

        for (uint32_t s = 0; s < subCount; ++s) {
            const size_t qh = subOff + s * 16;
            if (qh + 16 > data.size()) break;
            uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
            uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
            size_t pos = recOff;
            size_t end = (recOff + recSize <= data.size()) ? (recOff + recSize) : data.size();

            while (pos + 6 <= end) {
                uint16_t recId = read_le<uint16_t>(&data[pos]);
                uint32_t rsize = read_le<uint32_t>(&data[pos + 2]);
                if (rsize < 6 || pos + rsize > end) break;

                if ((recId == 0x003c || recId == 0x0003) && rsize >= 0x38) {
                    FSX_BGLAirport ap = {};
                    int32_t lonI   = read_le<int32_t>(&data[pos + 0x0c]);
                    int32_t latI   = read_le<int32_t>(&data[pos + 0x10]);
                    int32_t altMm  = read_le<int32_t>(&data[pos + 0x14]);
                    uint32_t icaoU = read_le<uint32_t>(&data[pos + 0x28]);
                    decode_icao(icaoU, ap.icao);
                    ap.lonDeg = bgl_lon_to_deg(lonI);
                    ap.latDeg = bgl_lat_to_deg(latI);
                    ap.altMeters = static_cast<float>(altMm) / 1000.0f;

                    struct TaxiPt { double lat, lon; };
                    std::vector<TaxiPt> taxiPts;

                    size_t sub = pos + 0x38;
                    size_t apEnd = pos + rsize;
                    while (sub + 6 <= apEnd) {
                        uint16_t sid   = read_le<uint16_t>(&data[sub]);
                        uint32_t ssize = read_le<uint32_t>(&data[sub + 2]);
                        if (ssize < 6 || sub + ssize > apEnd) break;

                        if (sid == 0x0004 && ssize >= 0x2c && ap.runwayCount < 4) {
                            FSX_BGLRunway& rw = ap.runways[ap.runwayCount++];
                            rw.surface      = static_cast<uint8_t>(read_le<uint16_t>(&data[sub + 6]));
                            rw.rwyNumber    = data[sub + 8];
                            rw.lonDeg       = bgl_lon_to_deg(read_le<int32_t>(&data[sub + 0x14]));
                            rw.latDeg       = bgl_lat_to_deg(read_le<int32_t>(&data[sub + 0x18]));
                            rw.altMeters    = static_cast<float>(read_le<int32_t>(&data[sub + 0x1c])) / 1000.0f;
                            rw.lengthMeters = read_le<float>(&data[sub + 0x20]);
                            rw.widthMeters  = read_le<float>(&data[sub + 0x24]);
                            rw.headingDeg   = read_le<float>(&data[sub + 0x28]);
                        } else if (sid == 0x001a && ssize >= 8) {
                            uint16_t cnt = read_le<uint16_t>(&data[sub + 6]);
                            for (uint16_t k = 0; k < cnt && (8 + (k + 1) * 12) <= ssize; ++k) {
                                const size_t pOff = sub + 8 + k * 12;
                                TaxiPt pt;
                                pt.lon = bgl_lon_to_deg(read_le<int32_t>(&data[pOff + 4]));
                                pt.lat = bgl_lat_to_deg(read_le<int32_t>(&data[pOff + 8]));
                                taxiPts.push_back(pt);
                            }
                        } else if (sid == 0x001c && ssize >= 8) {
                            uint16_t cnt = read_le<uint16_t>(&data[sub + 6]);
                            for (uint16_t k = 0; k < cnt && (8 + (k + 1) * 20) <= ssize; ++k) {
                                const size_t pOff = sub + 8 + k * 20;
                                uint16_t i0 = read_le<uint16_t>(&data[pOff]);
                                uint16_t i1 = read_le<uint16_t>(&data[pOff + 2]);
                                uint8_t pathType = data[pOff + 4] & 0x0Fu;
                                float w     = read_le<float>(&data[pOff + 8]);
                                // Only render real paved TAXI paths (1). Skip RUNWAY (2),
                                // PARKING (3), invisible routing PATH (4), CLOSED (5),
                                // and VEHICLE service roads (6) so hub airports like EGLL
                                // do not turn into a spiderweb of crossing asphalt/lines.
                                if (pathType == 1 && i0 < taxiPts.size() && i1 < taxiPts.size() && w > 1.0f && w < 200.0f) {
                                    FSX_BGLTaxiPath tp = {};
                                    tp.startLatDeg = taxiPts[i0].lat;
                                    tp.startLonDeg = taxiPts[i0].lon;
                                    tp.endLatDeg   = taxiPts[i1].lat;
                                    tp.endLonDeg   = taxiPts[i1].lon;
                                    tp.altMeters   = ap.altMeters;
                                    tp.widthMeters = w;
                                    tp.surface     = data[pOff + 7];
                                    g_taxiPaths.push_back(tp);
                                }
                            }
                        } else if (sid == 0x0037 && ssize >= 9) {
                            uint16_t vcnt = read_le<uint16_t>(&data[sub + 7]);
                            FSX_BGLApron apron = {};
                            apron.surface = data[sub + 6];
                            apron.altMeters = ap.altMeters;
                            apron.vertexCount = (vcnt <= 128) ? vcnt : 128;
                            for (int32_t v = 0; v < apron.vertexCount && (9 + (v + 1) * 8) <= static_cast<int32_t>(ssize); ++v) {
                                const size_t vOff = sub + 9 + v * 8;
                                apron.lonDeg[v] = bgl_lon_to_deg(read_le<int32_t>(&data[vOff]));
                                apron.latDeg[v] = bgl_lat_to_deg(read_le<int32_t>(&data[vOff + 4]));
                            }
                            if (apron.vertexCount >= 3) {
                                g_aprons.push_back(apron);
                            }
                        } else if (sid == 0x0012 && ssize >= 12) {
                            FSX_BGLComFreq com = {};
                            _snprintf_s(com.airportIcao, sizeof(com.airportIcao), _TRUNCATE, "%s", ap.icao);
                            com.comType = read_le<uint16_t>(&data[sub + 6]);
                            com.freqMhz = static_cast<float>(read_le<uint32_t>(&data[sub + 8])) / 1000000.0f;
                            size_t maxName = (ssize > 12) ? (ssize - 12) : 0;
                            size_t copyLen = (maxName < 31) ? maxName : 31;
                            for (size_t c = 0; c < copyLen && data[sub + 12 + c] != 0; ++c) {
                                com.name[c] = static_cast<char>(data[sub + 12 + c]);
                            }
                            if (com.freqMhz > 100.0f && com.freqMhz < 140.0f) {
                                g_comFreqs.push_back(com);
                            }
                        } else if (sid == 0x003d && ssize >= 8) {
                            uint16_t cnt = read_le<uint16_t>(&data[sub + 6]);
                            for (uint16_t k = 0; k < cnt && (8 + (k + 1) * 36) <= ssize; ++k) {
                                const size_t pOff = sub + 8 + k * 36;
                                FSX_BGLParking pk = {};
                                pk.radiusMeters = read_le<float>(&data[pOff + 4]);
                                pk.headingDeg   = read_le<float>(&data[pOff + 8]);
                                pk.lonDeg       = bgl_lon_to_deg(read_le<int32_t>(&data[pOff + 28]));
                                pk.latDeg       = bgl_lat_to_deg(read_le<int32_t>(&data[pOff + 32]));
                                pk.altMeters    = ap.altMeters;
                                if (pk.radiusMeters > 2.0f && pk.radiusMeters < 100.0f) {
                                    g_parkings.push_back(pk);
                                }
                            }
                        }
                        sub += ssize;
                    }
                    if (ap.icao[0] != '\0') {
                        g_airports.push_back(ap);
                    }
                }
                pos += rsize;
            }
            }
        } else if (secType == 0x13 || secType == 0x22) {
            for (uint32_t s = 0; s < subCount; ++s) {
                const size_t qh = subOff + s * 16;
                if (qh + 16 > data.size()) break;
                uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
                uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
                size_t pos = recOff;
                size_t end = (recOff + recSize <= data.size()) ? (recOff + recSize) : data.size();
                while (pos + 6 <= end) {
                    uint16_t rid = read_le<uint16_t>(&data[pos]);
                    uint32_t rsize = read_le<uint32_t>(&data[pos + 2]);
                    if (rsize < 6 || pos + rsize > end) break;
                    if (secType == 0x13 && rid == 0x0013 && rsize >= 40) {
                        FSX_BGLNavaid nav = {};
                        uint8_t vtype = data[pos + 6];
                        uint8_t flags = data[pos + 7];
                        nav.lonDeg    = bgl_lon_to_deg(read_le<int32_t>(&data[pos + 8]));
                        nav.latDeg    = bgl_lat_to_deg(read_le<int32_t>(&data[pos + 12]));
                        nav.altMeters = static_cast<float>(read_le<int32_t>(&data[pos + 16])) / 1000.0f;
                        nav.freqKhz   = static_cast<float>(read_le<uint32_t>(&data[pos + 20])) / 1000.0f;
                        nav.rangeNm   = read_le<float>(&data[pos + 24]) / 1852.0f;
                        float mv      = read_le<float>(&data[pos + 28]);
                        if (mv > 180.0f) mv -= 360.0f;
                        nav.magVarDeg = mv;
                        decode_icao(read_le<uint32_t>(&data[pos + 32]), nav.ident);
                        nav.hasDme = (flags & 0x01u) ? 1 : 0;
                        nav.type   = (vtype == 4) ? 6 : (nav.hasDme ? ((flags & 0x02u) ? 5 : 2) : 1);
                        size_t sub = pos + 40;
                        size_t rEnd = pos + rsize;
                        while (sub + 6 <= rEnd) {
                            uint16_t srid = read_le<uint16_t>(&data[sub]);
                            uint32_t ssz  = read_le<uint32_t>(&data[sub + 2]);
                            if (ssz < 6 || sub + ssz > rEnd) break;
                            if (srid == 0x0014 && ssz >= 16) {
                                nav.locHeadingDeg = read_le<float>(&data[sub + 8]);
                                nav.locWidthDeg   = read_le<float>(&data[sub + 12]);
                            } else if (srid == 0x0015 && ssz >= 28) {
                                nav.hasGs       = 1;
                                nav.gsLonDeg    = bgl_lon_to_deg(read_le<int32_t>(&data[sub + 8]));
                                nav.gsLatDeg    = bgl_lat_to_deg(read_le<int32_t>(&data[sub + 12]));
                                nav.gsAltMeters = static_cast<float>(read_le<int32_t>(&data[sub + 16])) / 1000.0f;
                                nav.gsPitchDeg  = read_le<float>(&data[sub + 24]);
                            } else if (srid == 0x0016 && ssz >= 24) {
                                nav.hasDme = 1;
                            } else if (srid == 0x0019 && ssz > 6) {
                                size_t nlen = ssz - 6;
                                if (nlen > 31) nlen = 31;
                                for (size_t c = 0; c < nlen && data[sub + 6 + c] != 0; ++c) {
                                    nav.name[c] = static_cast<char>(data[sub + 6 + c]);
                                }
                            }
                            sub += ssz;
                        }
                        if (nav.ident[0] && nav.freqKhz > 100000.0f) g_navaids.push_back(nav);
                    } else if (secType == 0x22 && rid == 0x0022 && rsize >= 24) {
                        FSX_BGLNavaid nav = {};
                        nav.type      = 8;
                        nav.lonDeg    = bgl_lon_to_deg(read_le<int32_t>(&data[pos + 8]));
                        nav.latDeg    = bgl_lat_to_deg(read_le<int32_t>(&data[pos + 12]));
                        float mv      = read_le<float>(&data[pos + 16]);
                        if (mv > 180.0f) mv -= 360.0f;
                        nav.magVarDeg = mv;
                        decode_icao(read_le<uint32_t>(&data[pos + 20]), nav.ident);
                        if (nav.ident[0]) g_navaids.push_back(nav);
                    }
                    pos += rsize;
                }
            }
        }
    }
    return static_cast<int>(g_airports.size());
}

int32_t __cdecl Terrain_GetAirportCount(void) { return static_cast<int32_t>(g_airports.size()); }
int __cdecl Terrain_GetAirport(int32_t index, FSX_BGLAirport* outAirport) {
    if (!outAirport || index < 0 || static_cast<size_t>(index) >= g_airports.size()) return -1;
    *outAirport = g_airports[static_cast<size_t>(index)];
    return 0;
}

int32_t __cdecl Terrain_GetTaxiPathCount(void) { return static_cast<int32_t>(g_taxiPaths.size()); }
int __cdecl Terrain_GetTaxiPath(int32_t index, FSX_BGLTaxiPath* outPath) {
    if (!outPath || index < 0 || static_cast<size_t>(index) >= g_taxiPaths.size()) return -1;
    *outPath = g_taxiPaths[static_cast<size_t>(index)];
    return 0;
}

int32_t __cdecl Terrain_GetApronCount(void) { return static_cast<int32_t>(g_aprons.size()); }
int __cdecl Terrain_GetApron(int32_t index, FSX_BGLApron* outApron) {
    if (!outApron || index < 0 || static_cast<size_t>(index) >= g_aprons.size()) return -1;
    *outApron = g_aprons[static_cast<size_t>(index)];
    return 0;
}

int32_t __cdecl Terrain_GetParkingCount(void) { return static_cast<int32_t>(g_parkings.size()); }
int __cdecl Terrain_GetParking(int32_t index, FSX_BGLParking* outParking) {
    if (!outParking || index < 0 || static_cast<size_t>(index) >= g_parkings.size()) return -1;
    *outParking = g_parkings[static_cast<size_t>(index)];
    return 0;
}

// Ordinal 30: Parse FSX OBX*.bgl section type 0x25 (SceneryObject placements) and 0x2b (MDLD models)
static int append_obx_objects_from_file(const char* obxPath, bool setLocalTexDir) {
    if (!g_terrainInitialized || !obxPath) return -1;
    FILE* f = fopen(obxPath, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize < 56) { fclose(f); return -1; }

    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), f);
    fclose(f);

    uint16_t magic = read_le<uint16_t>(&data[0]);
    uint16_t ver   = read_le<uint16_t>(&data[2]);
    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCt = read_le<uint32_t>(&data[0x14]);
    if (magic != 0x0201 || ver != 0x1992 || hdrSz + secCt * 20 > data.size()) return -1;

    if (setLocalTexDir) {
        std::string op(obxPath);
        size_t s1 = op.find_last_of("\\/");
        if (s1 != std::string::npos) {
            size_t s2 = op.find_last_of("\\/", s1 - 1);
            if (s2 != std::string::npos) g_localMdlTexDir = op.substr(0, s2 + 1) + "Texture\\";
        }
    }

    for (uint32_t i = 0; i < secCt; ++i) {
        const size_t sh = hdrSz + i * 20;
        uint32_t secType  = read_le<uint32_t>(&data[sh]);
        uint32_t subCount = read_le<uint32_t>(&data[sh + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sh + 12]);
        if (secType == 0x2b) {
            for (uint32_t s = 0; s < subCount; ++s) {
                const size_t qh = subOff + s * 16;
                if (qh + 16 > data.size()) break;
                uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
                uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
                if (recOff + 24 > data.size() || recOff + recSize > data.size() || recSize < 24) continue;
                uint32_t firstRel = read_le<uint32_t>(&data[recOff + 16]);
                if (firstRel < 24 || firstRel > recSize) continue;
                uint32_t cnt = firstRel / 24u;
                for (uint32_t k = 0; k < cnt; ++k) {
                    const size_t eOff = recOff + static_cast<size_t>(k) * 24u;
                    uint32_t mOff = read_le<uint32_t>(&data[eOff + 16]);
                    uint32_t mSz  = read_le<uint32_t>(&data[eOff + 20]);
                    if (mOff + mSz <= recSize && mSz >= 24) {
                        std::string gkey(reinterpret_cast<const char*>(&data[eOff]), 16);
                        g_localMdlBytes[gkey].assign(data.begin() + recOff + mOff, data.begin() + recOff + mOff + mSz);
                    }
                }
            }
            continue;
        }
        if (secType == 0x23) {
            for (uint32_t s = 0; s < subCount; ++s) {
                const size_t qh = subOff + s * 16;
                if (qh + 16 > data.size()) break;
                uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
                uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
                if (recOff + recSize > data.size() || recSize < 20) continue;
                for (size_t ep = recOff; ep + 20 <= recOff + recSize; ep += 20) {
                    double mnLon = bgl_lon_to_deg(read_le<int32_t>(&data[ep + 0]));
                    double mnLat = bgl_lat_to_deg(read_le<int32_t>(&data[ep + 4]));
                    double mxLon = bgl_lon_to_deg(read_le<int32_t>(&data[ep + 8]));
                    double mxLat = bgl_lat_to_deg(read_le<int32_t>(&data[ep + 12]));
                    uint32_t exFlags = read_le<uint32_t>(&data[ep + 16]);
                    if (mnLat >= -90.0 && mxLat <= 90.0 && mnLat < mxLat &&
                        mnLon >= -180.0 && mxLon <= 180.0 && mnLon < mxLon) {
                        g_bglExclusions.push_back({mnLat, mxLat, mnLon, mxLon, exFlags});
                    }
                }
            }
            continue;
        }
        if (secType != 0x25) continue;

        for (uint32_t s = 0; s < subCount; ++s) {
            const size_t qh = subOff + s * 16;
            if (qh + 16 > data.size()) break;
            uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
            uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
            size_t pos = recOff;
            size_t end = (recOff + recSize <= data.size()) ? (recOff + recSize) : data.size();

            while (pos + 4 <= end) {
                uint16_t rid    = read_le<uint16_t>(&data[pos]);
                uint16_t rsize  = read_le<uint16_t>(&data[pos + 2]);
                if (rsize < 4 || pos + rsize > end) break;
                if (rsize < 24 || (rid != 0x000a && rid != 0x000b && rid != 0x000c && rid != 0x000e)) {
                    pos += rsize;
                    continue;
                }

                FSX_BGLObject obj = {};
                FSX_BGLObjectDetail det = {};
                obj.typeId     = rid;
                obj.lonDeg     = bgl_lon_to_deg(read_le<int32_t>(&data[pos + 4]));
                obj.latDeg     = bgl_lat_to_deg(read_le<int32_t>(&data[pos + 8]));
                obj.altMeters  = static_cast<float>(read_le<int32_t>(&data[pos + 12])) / 1000.0f;
                uint16_t flags = read_le<uint16_t>(&data[pos + 16]);
                uint16_t pitU  = read_le<uint16_t>(&data[pos + 18]);
                uint16_t bnkU  = read_le<uint16_t>(&data[pos + 20]);
                uint16_t hdgU  = read_le<uint16_t>(&data[pos + 22]);
                obj.headingDeg = static_cast<float>(hdgU) * (360.0f / 65536.0f);

                det.latDeg     = obj.latDeg;
                det.lonDeg     = obj.lonDeg;
                det.altMeters  = obj.altMeters;
                det.headingDeg = obj.headingDeg;
                det.pitchDeg   = static_cast<float>(pitU) * (360.0f / 65536.0f);
                det.bankDeg    = static_cast<float>(bnkU) * (360.0f / 65536.0f);
                det.typeId     = rid;
                det.flags      = flags;
                det.scale      = 1.0f;

                if (rid == 0x000b) {
                    if (rsize >= 64) {
                        memcpy(det.guid, &data[pos + 44], 16);
                        det.scale = read_le<float>(&data[pos + 60]);
                    } else if (rsize >= 48) {
                        memcpy(det.guid, &data[pos + 28], 16);
                        det.scale = read_le<float>(&data[pos + 44]);
                    }
                } else if (rid == 0x000a && rsize >= 90) {
                    det.scale = read_le<float>(&data[pos + 44]);
                    const uint8_t* gb = &data[pos + 48];
                    det.gbShape  = read_le<uint16_t>(gb + 4);
                    det.sizeX    = read_le<uint16_t>(gb + 6);
                    det.sizeZ    = read_le<uint16_t>(gb + 8);
                    det.botTex   = read_le<uint16_t>(gb + 10);
                    det.sizeBotY = read_le<uint16_t>(gb + 12);
                    det.texBotX  = read_le<uint16_t>(gb + 14);
                    det.texBotZ  = read_le<uint16_t>(gb + 16);
                    det.winTex   = read_le<uint16_t>(gb + 18);
                    det.sizeWinY = read_le<uint16_t>(gb + 20);
                    det.texWinX  = read_le<uint16_t>(gb + 22);
                    det.texWinY  = read_le<uint16_t>(gb + 24);
                    det.texWinZ  = read_le<uint16_t>(gb + 26);
                    det.topTex   = read_le<uint16_t>(gb + 28);
                    det.sizeTopY = read_le<uint16_t>(gb + 30);
                    det.texTopX  = read_le<uint16_t>(gb + 32);
                    det.texTopZ  = read_le<uint16_t>(gb + 34);
                    det.roofTex  = read_le<uint16_t>(gb + 36);
                    det.texRoofX = read_le<uint16_t>(gb + 38);
                    det.texRoofZ = read_le<uint16_t>(gb + 40);
                    if (det.gbShape == 6 && rsize >= 98) {
                        det.sizeRoofY = read_le<uint16_t>(gb + 42);
                        det.texRoofY  = read_le<uint16_t>(gb + 44);
                        det.gableTex  = read_le<uint16_t>(gb + 46);
                        det.texGable  = (rsize >= 100) ? read_le<uint16_t>(gb + 48) : 256;
                    } else if (det.gbShape == 7 && rsize >= 94) {
                        det.sizeRoofY = read_le<uint16_t>(gb + 42);
                        det.texRoofY  = (rsize >= 96) ? read_le<uint16_t>(gb + 44) : 256;
                    }
                } else if (rid == 0x000c && rsize >= 52) {
                    det.poleHeight = read_le<float>(&data[pos + 44]);
                    det.sockLength = read_le<float>(&data[pos + 48]);
                }

                if (det.scale <= 0.01f || det.scale > 50.0f) det.scale = 1.0f;
                obj.scale = det.scale;
                g_objects.push_back(obj);
                g_objectsDetail.push_back(det);
                pos += rsize;
            }
        }
    }
    return static_cast<int>(g_objects.size());
}

int __cdecl Terrain_LoadOBXObjects(const char* obxPath) {
    if (!g_terrainInitialized || !obxPath) return -1;
    g_objects.clear();
    g_objectsDetail.clear();
    g_localMdlBytes.clear();
    return append_obx_objects_from_file(obxPath, true);
}

int32_t __cdecl Terrain_GetObjectCount(void) { return static_cast<int32_t>(g_objects.size()); }
int __cdecl Terrain_GetObject(int32_t index, FSX_BGLObject* outObj) {
    if (!outObj || index < 0 || static_cast<size_t>(index) >= g_objects.size()) return -1;
    *outObj = g_objects[static_cast<size_t>(index)];
    return 0;
}

// Ordinal 48: Full detail record for OBX SceneryObject
int __cdecl Terrain_GetObjectDetail(int32_t index, FSX_BGLObjectDetail* outObj) {
    if (!outObj || index < 0 || static_cast<size_t>(index) >= g_objectsDetail.size()) return -1;
    *outObj = g_objectsDetail[static_cast<size_t>(index)];
    return 0;
}

static void index_mdl_bgls_in_dir(const char* sceneryDir, const char* texDir) {
    char pat[MAX_PATH] = {};
    _snprintf_s(pat, sizeof(pat), _TRUNCATE, "%s\\*.bgl", sceneryDir);
    WIN32_FIND_DATAA fd = {};
    HANDLE hFind = FindFirstFileA(pat, &fd);
    if (hFind == INVALID_HANDLE_VALUE) return;
    do {
        char bglPath[MAX_PATH] = {};
        _snprintf_s(bglPath, sizeof(bglPath), _TRUNCATE, "%s\\%s", sceneryDir, fd.cFileName);
        FILE* f = fopen(bglPath, "rb");
        if (!f) continue;
        uint8_t hdr[0x38] = {};
        if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr)) { fclose(f); continue; }
        if (read_le<uint16_t>(&hdr[0]) != 0x0201 || read_le<uint16_t>(&hdr[2]) != 0x1992) { fclose(f); continue; }
        uint32_t hdrSz = read_le<uint32_t>(&hdr[4]);
        uint32_t secCt = read_le<uint32_t>(&hdr[0x14]);
        if (secCt == 0 || secCt > 256) { fclose(f); continue; }
        std::vector<uint8_t> secTbl(secCt * 20);
        fseek(f, static_cast<long>(hdrSz), SEEK_SET);
        if (fread(secTbl.data(), 1, secTbl.size(), f) != secTbl.size()) { fclose(f); continue; }
        for (uint32_t s = 0; s < secCt; ++s) {
            uint32_t stype  = read_le<uint32_t>(&secTbl[s * 20]);
            uint32_t subCt  = read_le<uint32_t>(&secTbl[s * 20 + 8]);
            uint32_t subOff = read_le<uint32_t>(&secTbl[s * 20 + 12]);
            if (stype != 0x2b || subCt == 0 || subCt > 1024) continue;
            std::vector<uint8_t> qTbl(subCt * 16);
            fseek(f, static_cast<long>(subOff), SEEK_SET);
            if (fread(qTbl.data(), 1, qTbl.size(), f) != qTbl.size()) continue;
            for (uint32_t q = 0; q < subCt; ++q) {
                uint32_t recOff  = read_le<uint32_t>(&qTbl[q * 16 + 8]);
                uint32_t recSize = read_le<uint32_t>(&qTbl[q * 16 + 12]);
                if (recSize < 24) continue;
                uint8_t firstEntry[24] = {};
                fseek(f, static_cast<long>(recOff), SEEK_SET);
                if (fread(firstEntry, 1, 24, f) != 24) continue;
                uint32_t firstRel = read_le<uint32_t>(&firstEntry[16]);
                if (firstRel < 24 || firstRel > recSize || firstRel > 1024u * 1024u) continue;
                uint32_t cnt = firstRel / 24u;
                std::vector<uint8_t> entries(cnt * 24u);
                fseek(f, static_cast<long>(recOff), SEEK_SET);
                if (fread(entries.data(), 1, entries.size(), f) != entries.size()) continue;
                for (uint32_t k = 0; k < cnt; ++k) {
                    const uint8_t* ep = &entries[k * 24u];
                    uint32_t mOff = read_le<uint32_t>(ep + 16);
                    uint32_t mSz  = read_le<uint32_t>(ep + 20);
                    if (mOff + mSz <= recSize && mSz >= 24) {
                        std::string gkey(reinterpret_cast<const char*>(ep), 16);
                        g_globalMdlIndex[gkey] = {bglPath, texDir, recOff + mOff, mSz};
                    }
                }
            }
        }
        fclose(f);
    } while (FindNextFileA(hFind, &fd));
    FindClose(hFind);
}

// Ordinal 49: Resolve raw RIFF/MDLX bytes + texture folder for any 16-byte FSX object GUID
int __cdecl Terrain_GetMDLByGUID(const char* fsxRoot, const uint8_t guid[16],
                                 uint8_t* outBuf, uint32_t maxBytes, uint32_t* outSize,
                                 char* outTexDir, int maxDirLen) {
    if (!guid || !outSize) return -1;
    static std::mutex s_mdlMtx;
    std::lock_guard<std::mutex> lock(s_mdlMtx);
    std::string gkey(reinterpret_cast<const char*>(guid), 16);
    auto itLoc = g_localMdlBytes.find(gkey);
    if (itLoc != g_localMdlBytes.end()) {
        *outSize = static_cast<uint32_t>(itLoc->second.size());
        if (outTexDir && maxDirLen > 0) _snprintf_s(outTexDir, static_cast<size_t>(maxDirLen), _TRUNCATE, "%s", g_localMdlTexDir.c_str());
        if (outBuf && maxBytes >= *outSize) {
            memcpy(outBuf, itLoc->second.data(), *outSize);
            return 0;
        }
        return (outBuf == nullptr) ? 1 : -2;
    }

    if (fsxRoot && *fsxRoot && g_globalMdlIndexedRoot != fsxRoot) {
        g_globalMdlIndex.clear();
        char sDir[MAX_PATH] = {}, tDir[MAX_PATH] = {};
        const char* const kLibPacks[] = {
            "Global", "BASE",
            "EURW", "EURE",
            "NAMW", "NAMC", "NAME",
            "ASIA", "OCEN", "AFRI", "SAME", "AUST"
        };
        for (const char* pack : kLibPacks) {
            _snprintf_s(sDir, sizeof(sDir), _TRUNCATE, "%s\\Scenery\\%s\\scenery", fsxRoot, pack);
            _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\Scenery\\%s\\Texture\\", fsxRoot, pack);
            index_mdl_bgls_in_dir(sDir, tDir);
        }
        // Dynamically index every hero city pack (Berlin, LasVegas, Rio, StMaarten, Istanbul, etc.)
        char citiesGlob[MAX_PATH] = {};
        _snprintf_s(citiesGlob, sizeof(citiesGlob), _TRUNCATE, "%s\\Scenery\\Cities\\*", fsxRoot);
        WIN32_FIND_DATAA cfd = {};
        HANDLE hCities = FindFirstFileA(citiesGlob, &cfd);
        if (hCities != INVALID_HANDLE_VALUE) {
            do {
                if ((cfd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) == 0) continue;
                if (cfd.cFileName[0] == '.') continue;
                _snprintf_s(sDir, sizeof(sDir), _TRUNCATE, "%s\\Scenery\\Cities\\%s\\scenery", fsxRoot, cfd.cFileName);
                _snprintf_s(tDir, sizeof(tDir), _TRUNCATE, "%s\\Scenery\\Cities\\%s\\Texture\\", fsxRoot, cfd.cFileName);
                index_mdl_bgls_in_dir(sDir, tDir);
            } while (FindNextFileA(hCities, &cfd));
            FindClose(hCities);
        }
        g_globalMdlIndexedRoot = fsxRoot;
    }

    auto itGlob = g_globalMdlIndex.find(gkey);
    if (itGlob == g_globalMdlIndex.end()) return -1;
    const MdlBlobEntry& me = itGlob->second;
    *outSize = me.size;
    if (outTexDir && maxDirLen > 0) _snprintf_s(outTexDir, static_cast<size_t>(maxDirLen), _TRUNCATE, "%s", me.texDir.c_str());
    if (!outBuf || maxBytes < me.size) return (outBuf == nullptr) ? 1 : -2;

    FILE* f = fopen(me.filePath.c_str(), "rb");
    if (!f) return -1;
    fseek(f, static_cast<long>(me.offset), SEEK_SET);
    size_t rd = fread(outBuf, 1, me.size, f);
    fclose(f);
    return (rd == me.size) ? 0 : -1;
}

// Internal: append a real FSX CVX (0x65) vector BGL without clearing previously loaded neighbor tiles.
static int append_cvx_bgl(const char* bglPath) {
    if (!bglPath || !*bglPath) return -1;
    FILE* fp = nullptr;
    if (fopen_s(&fp, bglPath, "rb") != 0 || !fp) return -1;
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize < 0x38) { fclose(fp); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), fp);
    fclose(fp);

    if (read_le<uint16_t>(&data[0]) != 0x0201) return -1;
    ensure_terrain_cfg_loaded(bglPath);

    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCount = read_le<uint32_t>(&data[0x14]);

    for (uint32_t s = 0; s < secCount; ++s) {
        size_t sOff = hdrSz + s * 20;
        if (sOff + 20 > data.size()) break;
        uint32_t secType  = read_le<uint32_t>(&data[sOff]);
        uint32_t subCount = read_le<uint32_t>(&data[sOff + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sOff + 12]);
        if (secType != 0x65) continue;

        for (uint32_t sub = 0; sub < subCount; ++sub) {
            size_t shOff = subOff + sub * 16;
            if (shOff + 16 > data.size()) break;
            uint32_t qid  = read_le<uint32_t>(&data[shOff]);
            uint32_t roff = read_le<uint32_t>(&data[shOff + 8]);
            uint32_t rsz  = read_le<uint32_t>(&data[shOff + 12]);
            if (roff + rsz > data.size() || rsz < 0x20) continue;

            const uint8_t* rec = &data[roff];
            uint32_t recHdrSz = read_le<uint32_t>(&rec[0x10]);
            if (0x20 + recHdrSz > rsz) continue;

            int level = 0;
            double lat0 = 0, lat1 = 0, lon0 = 0, lon1 = 0;
            qid_to_bounds(qid, level, lat0, lat1, lon0, lon1);

            // Walk prop dict [propGuid(16), vlen(u32), val(vlen)] keyed by offset p inside recHdr
            std::unordered_map<uint32_t, const TerrainCfgEntry*> propCfg;
            for (uint32_t p = 0; p + 20 <= recHdrSz; ) {
                uint32_t vlen = read_le<uint32_t>(&rec[0x20 + p + 16]);
                if (p + 20 + vlen > recHdrSz) break;
                if (vlen == 16) {
                    std::string key(reinterpret_cast<const char*>(&rec[0x20 + p + 20]), 16);
                    auto it = g_terrainCfgByGuid.find(key);
                    if (it != g_terrainCfgByGuid.end()) {
                        propCfg[p] = &g_terrainCfgList[it->second];
                    }
                }
                p += 20u + vlen;
            }

            uint32_t pos = 0x20 + recHdrSz;
            while (pos + 10 <= rsz) {
                uint32_t nParts = read_le<uint32_t>(&rec[pos]);
                uint16_t nProps = read_le<uint16_t>(&rec[pos + 8]);
                pos += 10;
                if (pos + 4u * nProps > rsz) break;

                const TerrainCfgEntry* matchedCfg = nullptr;
                for (uint16_t pr = 0; pr < nProps; ++pr) {
                    uint32_t pv = read_le<uint32_t>(&rec[pos + 4u * pr]);
                    auto it = propCfg.find(pv);
                    if (it != propCfg.end() && it->second->kind != 0) {
                        matchedCfg = it->second;
                    }
                }
                pos += 4u * nProps;

                for (uint32_t part = 0; part < nParts; ++part) {
                    if (pos + 6 > rsz) { pos = rsz; break; }
                    uint32_t nPts = read_le<uint32_t>(&rec[pos]);
                    uint8_t  f0   = rec[pos + 4];
                    uint8_t  f1   = rec[pos + 5];
                    pos += 6;

                    std::vector<std::pair<int32_t, int32_t>> rawPts;
                    rawPts.reserve(nPts);

                    if (f1 == 2) {
                        if (pos >= rsz) { pos = rsz; break; }
                        uint8_t bpc = rec[pos++];
                        if (bpc == 0 || bpc > 24) { pos = rsz; break; }
                        uint32_t nbytes = (nPts * 2u * static_cast<uint32_t>(bpc) + 7u) / 8u;
                        if (pos + nbytes > rsz) { pos = rsz; break; }
                        size_t bitPos = 0;
                        for (uint32_t pt = 0; pt < nPts; ++pt) {
                            int32_t ix = static_cast<int32_t>(unpack_bits_le(&rec[pos], bitPos, bpc)); bitPos += bpc;
                            int32_t iy = static_cast<int32_t>(unpack_bits_le(&rec[pos], bitPos, bpc)); bitPos += bpc;
                            rawPts.emplace_back(ix, iy);
                        }
                        pos += nbytes;
                    } else if (f1 == 1) {
                        if (pos + 20 > rsz) { pos = rsz; break; }
                        int32_t x0 = read_le<int32_t>(&rec[pos]);
                        int32_t y0 = read_le<int32_t>(&rec[pos + 4]);
                        int32_t vx = read_le<int32_t>(&rec[pos + 8]);
                        int32_t vy = read_le<int32_t>(&rec[pos + 12]);
                        uint32_t payLen = read_le<uint32_t>(&rec[pos + 16]);
                        pos += 20;
                        if (pos + payLen > rsz) { pos = rsz; break; }
                        int32_t x = x0, y = y0;
                        rawPts.emplace_back(x, y);
                        if (nPts > 1) {
                            x += vx; y += vy;
                            rawPts.emplace_back(x, y);
                        }
                        if (nPts > 2) {
                            std::vector<int32_t> deltas((nPts - 2u) * 2u, 0);
                            ptc_bpdec(&rec[pos], static_cast<int>(payLen), 0, deltas.data(), static_cast<int>(deltas.size()), 1);
                            for (uint32_t k = 0; k < nPts - 2; ++k) {
                                vx += deltas[k * 2];
                                vy += deltas[k * 2 + 1];
                                x += vx; y += vy;
                                rawPts.emplace_back(x, y);
                            }
                        }
                        pos += payLen;
                    } else {
                        pos = rsz;
                        break;
                    }

                    float singleZ = 0.0f;
                    bool hasSingleZ = false;
                    std::vector<float> zVerts;
                    if (f0 & 1) {
                        if (pos + nPts * 4u > rsz) { pos = rsz; break; }
                        zVerts.resize(nPts);
                        memcpy(zVerts.data(), &rec[pos], nPts * 4u);
                        pos += nPts * 4u;
                    } else if (f0 & 2) {
                        if (pos + 4 > rsz) { pos = rsz; break; }
                        singleZ = read_le<float>(&rec[pos]);
                        hasSingleZ = true;
                        pos += 4;
                    }

                    if (!matchedCfg || rawPts.size() < 2) continue;

                    double minLat = 90.0, maxLat = -90.0, minLon = 180.0, maxLon = -180.0;
                    std::vector<double> lats, lons;
                    lats.reserve(rawPts.size());
                    lons.reserve(rawPts.size());
                    for (const auto& pxy : rawPts) {
                        double lon = lon0 + (static_cast<double>(pxy.first) / 32768.0) * (lon1 - lon0);
                        double lat = lat0 + (static_cast<double>(pxy.second) / 32768.0) * (lat1 - lat0);
                        if (lat < minLat) minLat = lat;
                        if (lat > maxLat) maxLat = lat;
                        if (lon < minLon) minLon = lon;
                        if (lon > maxLon) maxLon = lon;
                        lats.push_back(lat);
                        lons.push_back(lon);
                    }

                    if ((matchedCfg->isWater || matchedCfg->isShore)) {
                        CVXFeature feat;
                        feat.minLat = minLat; feat.maxLat = maxLat;
                        feat.minLon = minLon; feat.maxLon = maxLon;
                        feat.lats = std::move(lats);
                        feat.lons = std::move(lons);
                        if (hasSingleZ) {
                            feat.zMeters = singleZ;
                            feat.hasZ = true;
                        } else if (!zVerts.empty()) {
                            double sumZ = 0.0;
                            for (float zv : zVerts) sumZ += static_cast<double>(zv);
                            feat.zMeters = static_cast<float>(sumZ / static_cast<double>(zVerts.size()));
                            feat.hasZ = (feat.zMeters > 0.5f || feat.zMeters < -0.5f);
                        } else {
                            feat.zMeters = 0.0f;
                            feat.hasZ = false;
                        }
                        if (matchedCfg->isWater && nPts >= 3) {
                            g_cvxWater.push_back(std::move(feat));
                        } else if (matchedCfg->isShore) {
                            g_cvxShorelines.push_back(std::move(feat));
                        }
                    } else if (matchedCfg->kind == 7 && nPts >= 3) {
                        CVXAirportBackground ab;
                        ab.minLat = minLat; ab.maxLat = maxLat;
                        ab.minLon = minLon; ab.maxLon = maxLon;
                        ab.flags = matchedCfg->abFlags;
                        if (hasSingleZ) ab.zMeters = static_cast<double>(singleZ);
                        else if (!zVerts.empty()) ab.zMeters = static_cast<double>(zVerts[0]);
                        ab.lats = std::move(lats);
                        ab.lons = std::move(lons);
                        g_cvxAirportBgs.push_back(std::move(ab));
                    } else if (matchedCfg->kind >= 1 && matchedCfg->kind <= 4) {
                        CVXVectorLine vl;
                        vl.kind = matchedCfg->kind;
                        vl.widthMeters = matchedCfg->stripWidthMeters;
                        _snprintf_s(vl.texName, sizeof(vl.texName), _TRUNCATE, "%s", matchedCfg->tex0.c_str());
                        vl.minLat = minLat; vl.maxLat = maxLat;
                        vl.minLon = minLon; vl.maxLon = maxLon;
                        vl.lats = std::move(lats);
                        vl.lons = std::move(lons);
                        if (!zVerts.empty()) vl.alts = std::move(zVerts);
                        else if (hasSingleZ) vl.alts.assign(vl.lats.size(), singleZ);
                        g_cvxVectors.push_back(std::move(vl));
                    }
                }
            }
        }
    }
    return static_cast<int>(g_cvxWater.size() + g_cvxShorelines.size() + g_cvxAirportBgs.size() + g_cvxVectors.size());
}

// Ordinal 33: Load real FSX CVX (0x65) vector BGL (clears existing CVX data first for single-file callers)
int __cdecl Terrain_LoadCVXBGL(const char* bglPath) {
    g_cvxWater.clear();
    g_cvxShorelines.clear();
    g_cvxAirportBgs.clear();
    g_cvxVectors.clear();
    return append_cvx_bgl(bglPath);
}

int32_t __cdecl Terrain_GetCVXWaterCount(void) { return static_cast<int32_t>(g_cvxWater.size()); }
int32_t __cdecl Terrain_GetCVXShorelineCount(void) { return static_cast<int32_t>(g_cvxShorelines.size()); }

int32_t __cdecl Terrain_GetCVXShorelinePointCount(int32_t idx) {
    if (idx < 0 || static_cast<size_t>(idx) >= g_cvxShorelines.size()) return 0;
    return static_cast<int32_t>(g_cvxShorelines[static_cast<size_t>(idx)].lats.size());
}

int __cdecl Terrain_GetCVXShorelinePoint(int32_t idx, int32_t ptIdx, double* outLat, double* outLon) {
    if (!outLat || !outLon || idx < 0 || static_cast<size_t>(idx) >= g_cvxShorelines.size()) return -1;
    const auto& sh = g_cvxShorelines[static_cast<size_t>(idx)];
    if (ptIdx < 0 || static_cast<size_t>(ptIdx) >= sh.lats.size()) return -1;
    *outLat = sh.lats[static_cast<size_t>(ptIdx)];
    *outLon = sh.lons[static_cast<size_t>(ptIdx)];
    return 0;
}

int __cdecl Terrain_IsWaterAt(double latDeg, double lonDeg) {
    return point_in_cvx_water(latDeg, lonDeg) ? 1 : 0;
}

// Ordinal 65: Fast scanline rasterizer for CVX water polygons into an 8-bit mask (0=land, 255=water).
// Uses exact even-odd crossing rule with texel-center sampling matching Terrain_IsWaterAt.
int __cdecl Terrain_RasterizeWaterMask(double minLat, double minLon, double maxLat, double maxLon,
                                       int32_t width, int32_t height, uint8_t* outMask) {
    if (!outMask || width <= 0 || height <= 0 || maxLat <= minLat || maxLon <= minLon) return -1;
    const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
    memset(outMask, 0, total);
    if (g_cvxWater.empty()) return 0;

    const double invDLat = static_cast<double>(height) / (maxLat - minLat);
    const double dLat    = (maxLat - minLat) / static_cast<double>(height);
    const double invDLon = static_cast<double>(width) / (maxLon - minLon);
    const double dLon    = (maxLon - minLon) / static_cast<double>(width);

    // Reusable per-polygon temporary buffer so overlapping polygons union cleanly (matches Terrain_IsWaterAt).
    std::vector<double> xCross;
    xCross.reserve(64);
    int32_t polysDrawn = 0;

    for (const auto& poly : g_cvxWater) {
        if (poly.lats.size() < 3) continue;
        if (poly.maxLat < minLat || poly.minLat > maxLat || poly.maxLon < minLon || poly.minLon > maxLon) continue;

        int32_t y0 = static_cast<int32_t>(floor((poly.minLat - minLat) * invDLat));
        int32_t y1 = static_cast<int32_t>(ceil((poly.maxLat - minLat) * invDLat));
        if (y0 < 0) y0 = 0;
        if (y1 >= height) y1 = height - 1;

        const size_t n = poly.lats.size();
        for (int32_t py = y0; py <= y1; ++py) {
            const double lat = minLat + (static_cast<double>(py) + 0.5) * dLat;
            if (lat < poly.minLat || lat > poly.maxLat) continue;
            xCross.clear();
            for (size_t i = 0, j = n - 1; i < n; j = i++) {
                const double yi = poly.lats[i], xi = poly.lons[i];
                const double yj = poly.lats[j], xj = poly.lons[j];
                if ((yi > lat) != (yj > lat)) {
                    const double xInt = (xj - xi) * (lat - yi) / ((yj - yi) + 1e-15) + xi;
                    xCross.push_back(xInt);
                }
            }
            if (xCross.size() < 2) continue;
            std::sort(xCross.begin(), xCross.end());
            uint8_t* row = outMask + static_cast<size_t>(py) * static_cast<size_t>(width);
            for (size_t k = 0; k + 1 < xCross.size(); k += 2) {
                const double lonA = xCross[k];
                const double lonB = xCross[k + 1];
                if (lonB < minLon || lonA > maxLon) continue;
                int32_t px0 = static_cast<int32_t>(ceil((lonA - minLon) * invDLon - 0.5));
                int32_t px1 = static_cast<int32_t>(floor((lonB - minLon) * invDLon - 0.5));
                if (px0 < 0) px0 = 0;
                if (px1 >= width) px1 = width - 1;
                for (int32_t px = px0; px <= px1; ++px) {
                    row[px] = 255;
                }
            }
        }
        ++polysDrawn;
    }
    return polysDrawn;
}

int __cdecl Terrain_IsAutogenExcludedAt(double latDeg, double lonDeg) {
    for (const auto& ab : g_cvxAirportBgs) {
        if ((ab.flags & 2) == 0 || ab.lats.size() < 3) continue;
        if (point_in_poly_latlon(ab.lats, ab.lons, ab.minLat, ab.maxLat, ab.minLon, ab.maxLon, latDeg, lonDeg)) {
            return 1;
        }
    }
    for (const auto& ex : g_bglExclusions) {
        if (latDeg >= ex.minLat && latDeg <= ex.maxLat && lonDeg >= ex.minLon && lonDeg <= ex.maxLon) {
            return 1;
        }
    }
    // Always keep runways + safety shoulders/overruns clear of autogen trees and buildings
    // even when a city scenery BGL relies on photoreal masking instead of a CVX ExcludeAutoGen polygon (e.g. EDDI).
    constexpr double kMPerLat = 111130.55;
    constexpr double kDegToRad = 0.017453292519943295;
    const double cosLat = cos(latDeg * kDegToRad);
    const double mPerLon = 111319.49 * ((cosLat > 0.05) ? cosLat : 0.05);
    for (const auto& ap : g_airports) {
        if (fabs(latDeg - ap.latDeg) > 0.06 || fabs(lonDeg - ap.lonDeg) > 0.09) continue;
        for (int r = 0; r < ap.runwayCount; ++r) {
            const auto& rw = ap.runways[r];
            const double dx = (lonDeg - rw.lonDeg) * mPerLon;
            const double dz = (latDeg - rw.latDeg) * kMPerLat;
            const double rad = static_cast<double>(rw.headingDeg) * kDegToRad;
            const double fx = sin(rad), fz = cos(rad);
            const double rx = cos(rad), rz = -sin(rad);
            const double along  = dx * fx + dz * fz;
            const double across = dx * rx + dz * rz;
            const double halfL = static_cast<double>(rw.lengthMeters) * 0.5 + 120.0;
            const double halfW = static_cast<double>(rw.widthMeters)  * 0.5 + 85.0;
            if (fabs(along) <= halfL && fabs(across) <= halfW) {
                return 1;
            }
        }
    }
    return 0;
}

int32_t __cdecl Terrain_GetAirportBackgroundCount(void) {
    return static_cast<int32_t>(g_cvxAirportBgs.size());
}

int __cdecl Terrain_GetAirportBackgroundInfo(int32_t idx, double* outElevM, int32_t* outFlags, int32_t* outPtCount) {
    if (idx < 0 || static_cast<size_t>(idx) >= g_cvxAirportBgs.size()) return -1;
    const auto& ab = g_cvxAirportBgs[static_cast<size_t>(idx)];
    if (outElevM) *outElevM = ab.zMeters;
    if (outFlags) *outFlags = ab.flags;
    if (outPtCount) *outPtCount = static_cast<int32_t>(ab.lats.size());
    return 0;
}

int __cdecl Terrain_GetAirportBackgroundPoint(int32_t idx, int32_t ptIdx, double* outLat, double* outLon) {
    if (!outLat || !outLon || idx < 0 || static_cast<size_t>(idx) >= g_cvxAirportBgs.size()) return -1;
    const auto& ab = g_cvxAirportBgs[static_cast<size_t>(idx)];
    if (ptIdx < 0 || static_cast<size_t>(ptIdx) >= ab.lats.size()) return -1;
    *outLat = ab.lats[static_cast<size_t>(ptIdx)];
    *outLon = ab.lons[static_cast<size_t>(ptIdx)];
    return 0;
}

int32_t __cdecl Terrain_GetCVXVectorCount(void) {
    return static_cast<int32_t>(g_cvxVectors.size());
}

int __cdecl Terrain_GetCVXVectorInfo(int32_t idx, int32_t* outKind, float* outWidthM,
                                     char* outTex, int32_t texLen, int32_t* outPtCount) {
    if (idx < 0 || static_cast<size_t>(idx) >= g_cvxVectors.size()) return -1;
    const auto& vl = g_cvxVectors[static_cast<size_t>(idx)];
    if (outKind) *outKind = vl.kind;
    if (outWidthM) *outWidthM = vl.widthMeters;
    if (outTex && texLen > 0) _snprintf_s(outTex, static_cast<size_t>(texLen), _TRUNCATE, "%s", vl.texName);
    if (outPtCount) *outPtCount = static_cast<int32_t>(vl.lats.size());
    return 0;
}

int __cdecl Terrain_GetCVXVectorPoint(int32_t idx, int32_t ptIdx, double* outLat, double* outLon, float* outAltM) {
    if (!outLat || !outLon || idx < 0 || static_cast<size_t>(idx) >= g_cvxVectors.size()) return -1;
    const auto& vl = g_cvxVectors[static_cast<size_t>(idx)];
    if (ptIdx < 0 || static_cast<size_t>(ptIdx) >= vl.lats.size()) return -1;
    *outLat = vl.lats[static_cast<size_t>(ptIdx)];
    *outLon = vl.lons[static_cast<size_t>(ptIdx)];
    if (outAltM) *outAltM = (static_cast<size_t>(ptIdx) < vl.alts.size()) ? vl.alts[static_cast<size_t>(ptIdx)] : -9999.0f;
    return 0;
}

// Ordinal 39: Load FSX TRQ1 (0x67) elevation BGL (dem0602.bgl / dem4km.bgl)
int __cdecl Terrain_LoadTRQ1BGL(const char* bglPath) {
    if (!bglPath || !*bglPath) return -1;
    if (g_loadedTrqPaths.count(bglPath)) return 0;
    FILE* fp = nullptr;
    if (fopen_s(&fp, bglPath, "rb") != 0 || !fp) return -1;
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize < 0x38) { fclose(fp); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), fp);
    fclose(fp);

    if (read_le<uint16_t>(&data[0]) != 0x0201) return -1;
    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCount = read_le<uint32_t>(&data[0x14]);

    int added = 0;
    for (uint32_t s = 0; s < secCount; ++s) {
        size_t sOff = hdrSz + s * 20;
        if (sOff + 20 > data.size()) break;
        uint32_t secType  = read_le<uint32_t>(&data[sOff]);
        uint32_t subCount = read_le<uint32_t>(&data[sOff + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sOff + 12]);
        if (secType != 0x67) continue;

        for (uint32_t sub = 0; sub < subCount; ++sub) {
            size_t shOff = subOff + sub * 16;
            if (shOff + 16 > data.size()) break;
            uint32_t qid  = read_le<uint32_t>(&data[shOff]);
            uint32_t roff = read_le<uint32_t>(&data[shOff + 8]);
            uint32_t rsz  = read_le<uint32_t>(&data[shOff + 12]);
            if (roff + 40 > data.size() || rsz < 40) continue;
            if (memcmp(&data[roff], "TRQ1", 4) != 0) continue;

            TRQ1Tile tile = {};
            tile.qid      = qid;
            qid_to_bounds(qid, tile.level, tile.lat0, tile.lat1, tile.lon0, tile.lon1);
            tile.compType = data[roff + 10];
            tile.cols     = read_le<uint16_t>(&data[roff + 24]);
            tile.rows     = read_le<uint16_t>(&data[roff + 28]);
            tile.scale    = 1.0f;
            tile.base     = 0.0f;
            tile.isDecoded = false;
            if (roff + 56 <= data.size() && memcmp(&data[roff + 40], "RCS1", 4) == 0) {
                tile.scale     = read_le<float>(&data[roff + 44]);
                tile.base      = read_le<float>(&data[roff + 48]);
                tile.minOffset = read_le<int16_t>(&data[roff + 54]);
            }
            if (tile.compType == 10 && roff + 56 + 36 <= data.size() &&
                memcmp(&data[roff + 56], "PTC\0", 4) == 0) {
                uint32_t mip0Off  = read_le<uint32_t>(&data[roff + 56 + 0x1c]);
                uint32_t mip0Size = read_le<uint32_t>(&data[roff + 56 + 0x20]);
                size_t absOff = static_cast<size_t>(roff) + 56 + mip0Off;
                if (absOff + 8 <= data.size() &&
                    memcmp(&data[absOff], "PTC+MSHM", 8) == 0) {
                    size_t avail = data.size() - absOff;
                    size_t copySz = (mip0Size > 0 && mip0Size <= avail) ? mip0Size : avail;
                    tile.ptcData.assign(&data[absOff], &data[absOff] + copySz);
                }
            }
            g_trq1Tiles.push_back(std::move(tile));
            ++added;
        }
    }
    g_loadedTrqPaths.insert(bglPath);
    return added;
}

int32_t __cdecl Terrain_GetTRQ1TileCount(void) { return static_cast<int32_t>(g_trq1Tiles.size()); }

// ── FSX Landclass / Region / Season / LCLookup (1-to-1 terrain texture mapping) ──
namespace {

struct LcGridTile {
    uint32_t qid;
    int      level;
    double   lat0, lat1, lon0, lon1;
    uint8_t  compType;
    uint16_t cols, rows;
    std::vector<uint8_t> payload;
    std::vector<uint8_t> decoded;
    bool     isDecoded;
};

struct LcLookupData {
    bool loaded = false;
    uint32_t numTextureSets = 0;
    uint32_t numRegions     = 0;
    uint32_t numLandClasses = 0;
    uint32_t tsOffset       = 0;
    uint32_t regOffset      = 0;
    std::vector<uint8_t> raw;
};

std::mutex              g_lcMutex;
std::vector<LcGridTile> g_worldLcTiles;
std::vector<LcGridTile> g_regionTiles;
std::vector<LcGridTile> g_seasonTiles[12];
LcLookupData            g_lcLookup;

struct LsbBitReader {
    const uint8_t* data;
    size_t         size;
    size_t         pos = 0;
    uint32_t       buf = 0;
    int            cnt = 0;

    uint32_t read_bit() {
        if (cnt == 0) {
            if (pos >= size) return 0;
            buf = data[pos++];
            cnt = 8;
        }
        uint32_t b = buf & 1u;
        buf >>= 1;
        --cnt;
        return b;
    }

    uint32_t read_bits(int n) {
        uint32_t v = 0;
        int shift = 0;
        while (n > 0) {
            if (cnt == 0) {
                if (pos >= size) return v;
                buf = data[pos++];
                cnt = 8;
            }
            int take = (n < cnt) ? n : cnt;
            v |= (buf & ((1u << take) - 1u)) << shift;
            buf >>= take;
            cnt -= take;
            shift += take;
            n -= take;
        }
        return v;
    }
};

static bool decompress_ds_lz1(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, size_t outLen) {
    if (srcLen < 5 || src[0] != 'D' || src[1] != 'S') return false;
    out.clear();
    out.reserve(outLen);
    LsbBitReader br{src + 4, srcLen - 4};
    while (out.size() < outLen) {
        uint32_t flag = br.read_bits(2);
        if (flag == 1) {
            out.push_back(static_cast<uint8_t>(br.read_bits(7) | 0x80u));
        } else if (flag == 2) {
            out.push_back(static_cast<uint8_t>(br.read_bits(7)));
        } else {
            uint32_t dist = 0;
            if (flag == 0) {
                dist = br.read_bits(6);
            } else {
                if (br.read_bit() == 0) dist = br.read_bits(8) + 0x40u;
                else                    dist = br.read_bits(12) + 0x140u;
            }
            if (dist == 0x113fu) continue;
            int zeros = 0;
            while (br.read_bit() == 0) {
                ++zeros;
                if (zeros > 15) return out.size() == outLen;
            }
            uint32_t length = (zeros == 0) ? 2u : (br.read_bits(zeros) + 1u + (1u << zeros));
            if (dist == 0 || dist > out.size()) return false;
            for (uint32_t i = 0; i < length && out.size() < outLen; ++i) {
                out.push_back(out[out.size() - dist]);
            }
        }
    }
    return out.size() == outLen;
}

struct BitpackReader {
    const uint8_t* data;
    size_t         size;
    size_t         pos = 0;
    int            cnt = 8;

    uint32_t read_bits(int n) {
        if (n <= 0) return 0;
        if (pos >= size) return 0;
        uint32_t b = static_cast<uint32_t>(data[pos]) >> (8 - cnt);
        if (n < cnt) {
            cnt -= n;
            return b & ((1u << n) - 1u);
        }
        uint32_t v = b;
        int shift = cnt;
        ++pos;
        cnt = 8;
        int rem = n - shift;
        while (rem > 0) {
            if (pos >= size) return v;
            uint32_t nb = static_cast<uint32_t>(data[pos]) >> (8 - cnt);
            if (rem < 8) {
                v |= (nb & ((1u << rem) - 1u)) << shift;
                cnt -= rem;
                break;
            }
            v |= nb << shift;
            shift += 8;
            ++pos;
            cnt = 8;
            rem -= 8;
        }
        return v;
    }
};

static void decode_bitpack8_rec(BitpackReader& br, uint8_t* out, int stride,
                                int x0, int y0, int w, int h,
                                int32_t pbase, uint32_t pnbits, uint32_t shift, uint32_t maxbits) {
    uint32_t vb = (pnbits < 8u) ? pnbits : 8u;
    uint32_t val = br.read_bits(static_cast<int>(vb));
    uint32_t c7 = (pnbits < 9u) ? 0u : (pnbits - 8u);
    int32_t cur = static_cast<int32_t>((val << ((c7 + shift) & 31u)) + static_cast<uint32_t>(pbase));
    uint32_t c_nbits = br.read_bits(4);
    if (c_nbits == 0) {
        uint8_t fill = static_cast<uint8_t>(cur & 0xff);
        for (int yy = y0; yy < y0 + h; ++yy) {
            memset(out + yy * stride + x0, fill, static_cast<size_t>(w));
        }
        return;
    }
    if (w > 7 && h > 7) {
        int cw = w >> 2;
        int ch = h >> 2;
        for (int r = 0; r < 4; ++r) {
            int rh = (r == 3) ? (h - ch * 3) : ch;
            for (int c = 0; c < 4; ++c) {
                int rw = (c == 3) ? (w - cw * 3) : cw;
                decode_bitpack8_rec(br, out, stride, x0 + c * cw, y0 + r * ch, rw, rh,
                                    cur, c_nbits, shift, maxbits);
            }
        }
    } else {
        uint32_t lb = (c_nbits < maxbits) ? c_nbits : maxbits;
        for (int yy = y0; yy < y0 + h; ++yy) {
            for (int xx = x0; xx < x0 + w; ++xx) {
                uint32_t d = br.read_bits(static_cast<int>(lb));
                out[yy * stride + xx] = static_cast<uint8_t>(((d << (shift & 31u)) + static_cast<uint32_t>(cur)) & 0xffu);
            }
        }
    }
}

static bool decode_bitpack8(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, int cols, int rows) {
    if (srcLen < 4 || cols <= 0 || rows <= 0) return false;
    BitpackReader br{src, srcLen};
    uint32_t nbytes  = br.read_bits(8);
    uint32_t shift   = br.read_bits(8);
    uint32_t baseRaw = br.read_bits(static_cast<int>(nbytes * 8u));
    int sbit = static_cast<int>((4u - (nbytes & 3u)) * 8u);
    int32_t base = (nbytes < 4u) ? (static_cast<int32_t>(baseRaw << sbit) >> sbit) : static_cast<int32_t>(baseRaw);
    uint32_t nbits   = br.read_bits(4);
    uint32_t maxbits = br.read_bits(4);
    if (maxbits == 0) maxbits = 16;

    out.assign(static_cast<size_t>(cols) * static_cast<size_t>(rows), 0);
    int cw = cols >> 2;
    int ch = rows >> 2;
    for (int r = 0; r < 4; ++r) {
        int rh = (r == 3) ? (rows - ch * 3) : ch;
        for (int c = 0; c < 4; ++c) {
            int rw = (c == 3) ? (cols - cw * 3) : cw;
            decode_bitpack8_rec(br, out.data(), cols, c * cw, r * ch, rw, rh, base, nbits, shift, maxbits);
        }
    }
    return true;
}

static bool load_trq1_grid_section(const char* bglPath, uint32_t targetSecType, std::vector<LcGridTile>& outTiles) {
    FILE* fp = nullptr;
    if (!bglPath || fopen_s(&fp, bglPath, "rb") != 0 || !fp) return false;
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize < 0x38) { fclose(fp); return false; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), fp);
    fclose(fp);

    if (read_le<uint16_t>(&data[0]) != 0x0201) return false;
    uint32_t hdrSz    = read_le<uint32_t>(&data[4]);
    uint32_t secCount = read_le<uint32_t>(&data[0x14]);

    outTiles.clear();
    for (uint32_t s = 0; s < secCount; ++s) {
        size_t sOff = hdrSz + s * 20;
        if (sOff + 20 > data.size()) break;
        uint32_t secType  = read_le<uint32_t>(&data[sOff]);
        uint32_t subCount = read_le<uint32_t>(&data[sOff + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sOff + 12]);
        if (secType != targetSecType) continue;

        outTiles.reserve(subCount);
        for (uint32_t sub = 0; sub < subCount; ++sub) {
            size_t shOff = subOff + sub * 16;
            if (shOff + 16 > data.size()) break;
            uint32_t qid  = read_le<uint32_t>(&data[shOff]);
            uint32_t roff = read_le<uint32_t>(&data[shOff + 8]);
            uint32_t rsz  = read_le<uint32_t>(&data[shOff + 12]);
            if (roff + 40 > data.size() || roff + rsz > data.size() || rsz < 40) continue;
            if (memcmp(&data[roff], "TRQ1", 4) != 0) continue;

            uint32_t payOff = read_le<uint32_t>(&data[roff + 4]);
            if (payOff < 40 || payOff >= rsz) continue;

            LcGridTile t = {};
            t.qid = qid;
            qid_to_bounds(qid, t.level, t.lat0, t.lat1, t.lon0, t.lon1);
            t.compType  = data[roff + 10];
            t.cols      = read_le<uint16_t>(&data[roff + 24]);
            t.rows      = read_le<uint16_t>(&data[roff + 28]);
            t.isDecoded = false;
            t.payload.assign(data.begin() + roff + payOff, data.begin() + roff + rsz);
            outTiles.push_back(std::move(t));
        }
    }
    return !outTiles.empty();
}

static bool sample_lc_grid(std::vector<LcGridTile>& tiles, double latDeg, double lonDeg, uint8_t& outVal) {
    for (auto& t : tiles) {
        if (latDeg >= t.lat0 && latDeg <= t.lat1 && lonDeg >= t.lon0 && lonDeg <= t.lon1) {
            if (!t.isDecoded) {
                size_t total = static_cast<size_t>(t.cols) * static_cast<size_t>(t.rows);
                bool ok = false;
                if (t.compType == 0 && t.payload.size() >= total) {
                    t.decoded.assign(t.payload.begin(), t.payload.begin() + total);
                    ok = true;
                } else if (t.compType == 1) {
                    ok = decompress_ds_lz1(t.payload.data(), t.payload.size(), t.decoded, total);
                } else if (t.compType == 6) {
                    ok = decode_bitpack8(t.payload.data(), t.payload.size(), t.decoded, t.cols, t.rows);
                } else if (t.compType == 7 && t.payload.size() > 8) {
                    uint32_t bpLen = read_le<uint32_t>(t.payload.data());
                    std::vector<uint8_t> bp;
                    if (decompress_ds_lz1(t.payload.data() + 4, t.payload.size() - 4, bp, bpLen)) {
                        ok = decode_bitpack8(bp.data(), bp.size(), t.decoded, t.cols, t.rows);
                    }
                }
                t.isDecoded = true;
                if (!ok) t.decoded.clear();
            }
            if (t.decoded.empty() || t.cols < 2 || t.rows < 2) return false;
            double u = (lonDeg - t.lon0) / (t.lon1 - t.lon0);
            double v = (t.lat1 - latDeg) / (t.lat1 - t.lat0);
            int col = static_cast<int>(u * (t.cols - 1) + 0.5);
            int row = static_cast<int>(v * (t.rows - 1) + 0.5);
            if (col < 0) col = 0; else if (col >= t.cols) col = t.cols - 1;
            if (row < 0) row = 0; else if (row >= t.rows) row = t.rows - 1;
            outVal = t.decoded[static_cast<size_t>(row) * t.cols + static_cast<size_t>(col)];
            return true;
        }
    }
    return false;
}

static bool load_lclookup_bgl(const char* path) {
    FILE* fp = nullptr;
    if (!path || fopen_s(&fp, path, "rb") != 0 || !fp) return false;
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize < 0x4c) { fclose(fp); return false; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    fread(data.data(), 1, data.size(), fp);
    fclose(fp);

    if (read_le<uint16_t>(&data[0]) != 0x0201) return false;
    uint32_t hdrSz    = read_le<uint32_t>(&data[4]);
    uint32_t secCount = read_le<uint32_t>(&data[0x14]);
    for (uint32_t s = 0; s < secCount; ++s) {
        size_t sOff = hdrSz + s * 20;
        if (sOff + 20 > data.size()) break;
        if (read_le<uint32_t>(&data[sOff]) != 0x6f) continue;
        uint32_t subOff = read_le<uint32_t>(&data[sOff + 12]);
        if (subOff + 16 > data.size()) break;
        uint32_t roff = read_le<uint32_t>(&data[subOff + 8]);
        uint32_t rsz  = read_le<uint32_t>(&data[subOff + 12]);
        if (roff + rsz > data.size() || rsz < 0x24) break;
        g_lcLookup.raw.assign(data.begin() + roff, data.begin() + roff + rsz);
        g_lcLookup.numTextureSets = read_le<uint32_t>(&g_lcLookup.raw[0x04]);
        g_lcLookup.numRegions     = read_le<uint32_t>(&g_lcLookup.raw[0x08]);
        g_lcLookup.numLandClasses = read_le<uint32_t>(&g_lcLookup.raw[0x0c]);
        g_lcLookup.tsOffset       = read_le<uint32_t>(&g_lcLookup.raw[0x14]);
        g_lcLookup.regOffset      = read_le<uint32_t>(&g_lcLookup.raw[0x18]);
        g_lcLookup.loaded = true;
        return true;
    }
    return false;
}

} // namespace

// Ordinal 41: Load FSX worldlc.bgl, regions.bgl, seasons.bgl, lclookup.bgl
int __cdecl Terrain_LoadLandClassBGLs(const char* worldLcPath, const char* regionsPath,
                                      const char* seasonsPath, const char* lclookupPath) {
    std::lock_guard<std::mutex> lock(g_lcMutex);
    bool okLc  = load_trq1_grid_section(worldLcPath, 0x68, g_worldLcTiles);
    bool okReg = load_trq1_grid_section(regionsPath, 0x6a, g_regionTiles);
    bool okSea = true;
    for (int m = 0; m < 12; ++m) {
        okSea &= load_trq1_grid_section(seasonsPath, 0x78u + static_cast<uint32_t>(m), g_seasonTiles[m]);
    }
    bool okLk  = load_lclookup_bgl(lclookupPath);
    return (okLc && okReg && okSea && okLk) ? 0 : -1;
}

static int resolve_lc_texture_prefix_locked(double latDeg, double lonDeg, int month1to12,
                                            int remapSlot, char* outPrefix, int maxLen) {
    if (!outPrefix || maxLen < 8) return -1;
    if (!g_lcLookup.loaded || g_worldLcTiles.empty() || g_regionTiles.empty()) return -1;

    uint8_t lc = 0, reg = 14, sea = 3;
    if (!sample_lc_grid(g_worldLcTiles, latDeg, lonDeg, lc)) return -1;
    sample_lc_grid(g_regionTiles, latDeg, lonDeg, reg);
    int mIdx = (month1to12 >= 1 && month1to12 <= 12) ? (month1to12 - 1) : 5;
    if (!g_seasonTiles[mIdx].empty()) {
        sample_lc_grid(g_seasonTiles[mIdx], latDeg, lonDeg, sea);
    }

    if (reg >= g_lcLookup.numRegions) reg = 0;
    if (lc >= g_lcLookup.numLandClasses) return -1;

    if (remapSlot >= 0 && remapSlot < 5 && g_lcLookup.raw.size() >= 0x24) {
        uint32_t remapOff = read_le<uint32_t>(&g_lcLookup.raw[0x20]);
        size_t entryOff = static_cast<size_t>(remapOff) + static_cast<size_t>(lc) * 5u + static_cast<size_t>(remapSlot);
        if (entryOff < g_lcLookup.raw.size()) {
            uint8_t mappedLc = g_lcLookup.raw[entryOff];
            if (mappedLc < g_lcLookup.numLandClasses) lc = mappedLc;
        }
    }

    size_t regPtrOff = static_cast<size_t>(g_lcLookup.regOffset) + static_cast<size_t>(reg) * 8u;
    if (regPtrOff + 4 > g_lcLookup.raw.size()) return -1;
    uint32_t lcTableOff = read_le<uint32_t>(&g_lcLookup.raw[regPtrOff]);
    size_t tsIdxOff = static_cast<size_t>(lcTableOff) + static_cast<size_t>(lc) * 4u;
    if (tsIdxOff + 4 > g_lcLookup.raw.size()) return -1;
    uint32_t tsId = read_le<uint32_t>(&g_lcLookup.raw[tsIdxOff]);
    if (tsId >= g_lcLookup.numTextureSets) return -1;

    size_t tsOff = static_cast<size_t>(g_lcLookup.tsOffset) + static_cast<size_t>(tsId) * 24u;
    if (tsOff + 4 > g_lcLookup.raw.size()) return -1;
    uint16_t texNum = read_le<uint16_t>(&g_lcLookup.raw[tsOff]);
    uint8_t  regIdx = g_lcLookup.raw[tsOff + 2];
    char regChar = (regIdx < 26) ? static_cast<char>('a' + regIdx) : 'a';

    static const char* kSeasons[5] = {"wi", "hw", "sp", "su", "fa"};
    const char* seaStr = (sea < 5) ? kSeasons[sea] : "su";

    _snprintf_s(outPrefix, static_cast<size_t>(maxLen), _TRUNCATE, "%03u%c2%s",
                static_cast<unsigned>(texNum), regChar, seaStr);
    return 0;
}

// Ordinal 57: Return raw region byte, landclass byte, and season byte at lat/lon
int __cdecl Terrain_GetRegionAndClassAt(double latDeg, double lonDeg, int month1to12,
                                        uint8_t* outRegion, uint8_t* outLandClass, uint8_t* outSeason) {
    std::lock_guard<std::mutex> lock(g_lcMutex);
    if (g_worldLcTiles.empty() || g_regionTiles.empty()) return -1;
    uint8_t lc = 0, reg = 14, sea = 3;
    if (!sample_lc_grid(g_worldLcTiles, latDeg, lonDeg, lc)) return -1;
    sample_lc_grid(g_regionTiles, latDeg, lonDeg, reg);
    int mIdx = (month1to12 >= 1 && month1to12 <= 12) ? (month1to12 - 1) : 5;
    if (!g_seasonTiles[mIdx].empty()) {
        sample_lc_grid(g_seasonTiles[mIdx], latDeg, lonDeg, sea);
    }
    if (outRegion) *outRegion = reg;
    if (outLandClass) *outLandClass = lc;
    if (outSeason) *outSeason = sea;
    return 0;
}

// Ordinal 42: Resolve exact FSX texture prefix (e.g. "069a2su") at lat/lon for month 1..12
int __cdecl Terrain_GetLandClassTexturePrefixAt(double latDeg, double lonDeg, int month1to12,
                                                char* outPrefix, int maxLen) {
    std::lock_guard<std::mutex> lock(g_lcMutex);
    return resolve_lc_texture_prefix_locked(latDeg, lonDeg, month1to12, -1, outPrefix, maxLen);
}

// Ordinal 43: Resolve exact FSX Airport-Background remapped texture prefix (lclookup slot 2 = lc=95/97/98/99)
// e.g. "142b2su" (dry Mediterranean tan in Greece/reg 14), "139b2su" (temperate Europe/US), "003b2su" (desert KEDW).
int __cdecl Terrain_GetAirportTexturePrefixAt(double latDeg, double lonDeg, int month1to12,
                                              char* outPrefix, int maxLen) {
    std::lock_guard<std::mutex> lock(g_lcMutex);
    return resolve_lc_texture_prefix_locked(latDeg, lonDeg, month1to12, 2, outPrefix, maxLen);
}

// Ordinal 72: Resolve exact FSX lclookup.bgl slope/rock remapped texture prefix
// (slopeSlot: 1 = mild slope, 2 = steep cliff/rock, 3 = airport bg, 4 = steep override).
int __cdecl Terrain_GetSlopeTexturePrefixAt(double latDeg, double lonDeg, int month1to12,
                                            int slopeSlot, char* outPrefix, int maxLen) {
    std::lock_guard<std::mutex> lock(g_lcMutex);
    const int slot = (slopeSlot >= 0 && slopeSlot < 5) ? slopeSlot : 2;
    return resolve_lc_texture_prefix_locked(latDeg, lonDeg, month1to12, slot, outPrefix, maxLen);
}

static void fsx_qmid_codes(double latDeg, double lonDeg, int& fc, int& fr, int& cc, int& rr) {
    double clat = (latDeg < -89.9) ? -89.9 : (latDeg > 89.9 ? 89.9 : latDeg);
    double clon = lonDeg;
    while (clon < -180.0) clon += 360.0;
    while (clon >= 180.0) clon -= 360.0;
    fc = static_cast<int>(floor((clon + 180.0) / 30.0));
    fr = static_cast<int>(floor((90.0 - clat) / 22.5));
    cc = static_cast<int>(floor((clon + 180.0) / 3.75));
    rr = static_cast<int>(floor((90.0 - clat) / 2.8125));
    if (fc < 0) fc = 0; else if (fc > 11) fc = 11;
    if (fr < 0) fr = 0; else if (fr > 7)  fr = 7;
    if (cc < 0) cc = 0; else if (cc > 95) cc = 95;
    if (rr < 0) rr = 0; else if (rr > 63) rr = 63;
}

int __cdecl Terrain_LoadNVXBGL(const char* bglPath);

// Ordinal 46: Stream all BGLs (APX, OBX, CVX, DEM, Base LC) for the FSX region containing (latDeg, lonDeg)
int __cdecl Terrain_LoadRegionAt(const char* fsxRoot, double latDeg, double lonDeg) {
    if (!g_terrainInitialized || !fsxRoot || !*fsxRoot) return -1;
    int fc = 0, fr = 0, cc = 0, rr = 0;
    fsx_qmid_codes(latDeg, lonDeg, fc, fr, cc, rr);

    char p[MAX_PATH] = {};
    if (!g_baseLcLoaded) {
        _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\BASE\\scenery\\dem4km.bgl", fsxRoot);
        Terrain_LoadTRQ1BGL(p);
        char pWorld[MAX_PATH] = {}, pReg[MAX_PATH] = {}, pSea[MAX_PATH] = {}, pLc[MAX_PATH] = {};
        _snprintf_s(pWorld, sizeof(pWorld), _TRUNCATE, "%s\\Scenery\\BASE\\scenery\\worldlc.bgl", fsxRoot);
        _snprintf_s(pReg,   sizeof(pReg),   _TRUNCATE, "%s\\Scenery\\BASE\\scenery\\regions.bgl", fsxRoot);
        _snprintf_s(pSea,   sizeof(pSea),   _TRUNCATE, "%s\\Scenery\\BASE\\scenery\\seasons.bgl", fsxRoot);
        _snprintf_s(pLc,    sizeof(pLc),    _TRUNCATE, "%s\\Scenery\\BASE\\scenery\\lclookup.bgl", fsxRoot);
        Terrain_LoadLandClassBGLs(pWorld, pReg, pSea, pLc);
        // Header-only scan of photoreal imagery BGL packs (Scenery\Cities, Addon Scenery, active scenery.cfg entries)
        std::unordered_set<std::string> scannedPhotoDirs;
        auto normLowerPath = [](const std::string& p) -> std::string {
            std::string out = p;
            for (char& c : out) {
                if (c == '/') c = '\\';
                else c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
            }
            while (!out.empty() && out.back() == '\\') out.pop_back();
            return out;
        };
        auto scanPhotorealBglDir = [&](const char* sceneryDir) {
            if (!sceneryDir || !*sceneryDir) return;
            std::string key = normLowerPath(sceneryDir);
            if (key.empty() || !scannedPhotoDirs.insert(key).second) return;
            char bglGlob[MAX_PATH] = {};
            _snprintf_s(bglGlob, sizeof(bglGlob), _TRUNCATE, "%s\\*.bgl", sceneryDir);
            WIN32_FIND_DATAA bfd = {};
            HANDLE hBgl = FindFirstFileA(bglGlob, &bfd);
            if (hBgl == INVALID_HANDLE_VALUE) return;
            do {
                if (bfd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
                char fullBgl[MAX_PATH] = {};
                _snprintf_s(fullBgl, sizeof(fullBgl), _TRUNCATE, "%s\\%s", sceneryDir, bfd.cFileName);
                std::lock_guard<std::mutex> lock(g_photoMutex);
                g_photoDb.loadBgl(fullBgl);
            } while (FindNextFileA(hBgl, &bfd));
            FindClose(hBgl);
        };

        // 1. Default FSX Scenery\Cities\*\scenery
        char citiesGlob[MAX_PATH] = {};
        _snprintf_s(citiesGlob, sizeof(citiesGlob), _TRUNCATE, "%s\\Scenery\\Cities\\*", fsxRoot);
        WIN32_FIND_DATAA fd = {};
        HANDLE hFind = FindFirstFileA(citiesGlob, &fd);
        if (hFind != INVALID_HANDLE_VALUE) {
            do {
                if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
                if (fd.cFileName[0] == '.') continue;
                char sDir[MAX_PATH] = {};
                _snprintf_s(sDir, sizeof(sDir), _TRUNCATE, "%s\\Scenery\\Cities\\%s\\scenery", fsxRoot, fd.cFileName);
                scanPhotorealBglDir(sDir);
            } while (FindNextFileA(hFind, &fd));
            FindClose(hFind);
        }

        // 2. Addon Scenery\scenery and Addon Scenery\*\scenery
        {
            char addonScen[MAX_PATH] = {};
            _snprintf_s(addonScen, sizeof(addonScen), _TRUNCATE, "%s\\Addon Scenery\\scenery", fsxRoot);
            scanPhotorealBglDir(addonScen);
            char addonGlob[MAX_PATH] = {};
            _snprintf_s(addonGlob, sizeof(addonGlob), _TRUNCATE, "%s\\Addon Scenery\\*", fsxRoot);
            WIN32_FIND_DATAA afd = {};
            HANDLE hAddon = FindFirstFileA(addonGlob, &afd);
            if (hAddon != INVALID_HANDLE_VALUE) {
                do {
                    if (!(afd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) continue;
                    if (afd.cFileName[0] == '.') continue;
                    if (_stricmp(afd.cFileName, "scenery") == 0 || _stricmp(afd.cFileName, "texture") == 0) continue;
                    char sDir[MAX_PATH] = {};
                    _snprintf_s(sDir, sizeof(sDir), _TRUNCATE, "%s\\Addon Scenery\\%s\\scenery", fsxRoot, afd.cFileName);
                    scanPhotorealBglDir(sDir);
                } while (FindNextFileA(hAddon, &afd));
                FindClose(hAddon);
            }
        }

        // 3. Active custom areas in scenery.cfg (FSX root, ProgramData\Microsoft\FSX, FSX-SE)
        auto parseSceneryCfg = [&](const char* cfgPath) {
            FILE* fp = nullptr;
            if (!cfgPath || fopen_s(&fp, cfgPath, "r") != 0 || !fp) return;
            char line[1024] = {};
            std::string localPath;
            bool isActive = true;
            auto flushArea = [&]() {
                if (isActive && !localPath.empty()) {
                    std::string low = normLowerPath(localPath);
                    // Skip default base world/numbered scenery directories (no resample photoreal imagery)
                    bool skipBase = (low.find("scenery\\base") != std::string::npos ||
                                     low.find("scenery\\world") != std::string::npos ||
                                     low.find("scenery\\global") != std::string::npos ||
                                     low.find("scenery\\props") != std::string::npos ||
                                     low.find("scenery\\cities\\") != std::string::npos);
                    if (!skipBase) {
                        size_t scPos = low.rfind("scenery\\");
                        if (scPos != std::string::npos && scPos + 12 == low.size()) {
                            bool allDigits = true;
                            for (size_t di = 0; di < 4; ++di) {
                                char dc = low[scPos + 8 + di];
                                if (dc < '0' || dc > '9') { allDigits = false; break; }
                            }
                            if (allDigits) skipBase = true;
                        }
                    }
                    if (!skipBase) {
                        char resolved[MAX_PATH] = {};
                        const bool isAbs = (localPath.size() >= 2 && localPath[1] == ':') ||
                                           (localPath.size() >= 2 && localPath[0] == '\\' && localPath[1] == '\\');
                        if (isAbs) {
                            _snprintf_s(resolved, sizeof(resolved), _TRUNCATE, "%s\\scenery", localPath.c_str());
                        } else {
                            _snprintf_s(resolved, sizeof(resolved), _TRUNCATE, "%s\\%s\\scenery", fsxRoot, localPath.c_str());
                        }
                        scanPhotorealBglDir(resolved);
                    }
                }
                localPath.clear();
                isActive = true;
            };
            while (fgets(line, sizeof(line), fp)) {
                char* s = line;
                while (*s == ' ' || *s == '\t') ++s;
                size_t len = strlen(s);
                while (len > 0 && (s[len - 1] == '\r' || s[len - 1] == '\n' || s[len - 1] == ' ' || s[len - 1] == '\t')) {
                    s[--len] = '\0';
                }
                if (len == 0 || s[0] == ';') continue;
                if (s[0] == '[') {
                    flushArea();
                } else if (_strnicmp(s, "Local=", 6) == 0) {
                    localPath = s + 6;
                    while (!localPath.empty() && (localPath.back() == '\\' || localPath.back() == '/')) localPath.pop_back();
                } else if (_strnicmp(s, "Active=", 7) == 0) {
                    isActive = (_stricmp(s + 7, "TRUE") == 0 || strcmp(s + 7, "1") == 0);
                }
            }
            flushArea();
            fclose(fp);
        };
        {
            char cfgPath[MAX_PATH] = {};
            _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\scenery.cfg", fsxRoot);
            parseSceneryCfg(cfgPath);
            char progData[MAX_PATH] = {};
            if (GetEnvironmentVariableA("ProgramData", progData, MAX_PATH) > 0) {
                _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\Microsoft\\FSX\\scenery.cfg", progData);
                parseSceneryCfg(cfgPath);
                _snprintf_s(cfgPath, sizeof(cfgPath), _TRUNCATE, "%s\\Microsoft\\FSX-SE\\scenery.cfg", progData);
                parseSceneryCfg(cfgPath);
            }
        }
        g_baseLcLoaded = true;
    }

    auto loadOnce = [&](const char* path, auto fn) {
        if (!path || !*path || g_loadedRegionFiles.count(path)) return;
        g_loadedRegionFiles[path] = true;
        fn(path);
    };

    // Border-aware QMID11 streaming: always load center cell, plus neighbor cells when within ~0.45 deg (~50 km) of a border
    double cellLonMin = -180.0 + static_cast<double>(cc) * 3.75;
    double cellLonMax = cellLonMin + 3.75;
    double cellLatMax = 90.0 - static_cast<double>(rr) * 2.8125;
    double cellLatMin = cellLatMax - 2.8125;
    int drMin = (cellLatMax - latDeg < 0.45) ? -1 : 0;
    int drMax = (latDeg - cellLatMin < 0.45) ?  1 : 0;
    int dcMin = (lonDeg - cellLonMin < 0.45) ? -1 : 0;
    int dcMax = (cellLonMax - lonDeg < 0.45) ?  1 : 0;

    for (int dr = drMin; dr <= drMax; ++dr) {
        for (int dc = dcMin; dc <= dcMax; ++dc) {
            double cLat = latDeg + static_cast<double>(dr) * 2.8125;
            double cLon = lonDeg + static_cast<double>(dc) * 3.75;
            if (cLat < -89.9 || cLat > 89.9) continue;
            int nfc = 0, nfr = 0, ncc = 0, nrr = 0;
            fsx_qmid_codes(cLat, cLon, nfc, nfr, ncc, nrr);

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\dem%02d%02d.bgl", fsxRoot, nfc, nfr, nfc, nfr);
            loadOnce(p, [](const char* fp) { Terrain_LoadTRQ1BGL(fp); });

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\NVX%02d%02d0.bgl", fsxRoot, nfc, nfr, nfc, nfr);
            loadOnce(p, [](const char* fp) { Terrain_LoadNVXBGL(fp); });

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\APX%02d%02d0.bgl", fsxRoot, nfc, nfr, ncc, nrr);
            loadOnce(p, [](const char* fp) {
                Terrain_LoadBGLAirports(fp);
                append_obx_objects_from_file(fp, false);
            });

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\OBX%02d%02d0.bgl", fsxRoot, nfc, nfr, ncc, nrr);
            loadOnce(p, [](const char* fp) { Terrain_LoadOBXObjects(fp); });

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\BRX%02d%02d0.bgl", fsxRoot, nfc, nfr, ncc, nrr);
            loadOnce(p, [](const char* fp) { append_obx_objects_from_file(fp, false); });

            _snprintf_s(p, sizeof(p), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\cvx%02d%02d.bgl", fsxRoot, nfc, nfr, ncc, nrr);
            loadOnce(p, [](const char* fp) { append_cvx_bgl(fp); });
        }
    }

    // Global continental city/landmark packs (all 10 FSX regions), spatially filtered to ~1.2 deg around (latDeg, lonDeg)
    {
        auto bglNearRegion = [&](const char* bglPath) -> bool {
            FILE* bf = nullptr;
            if (fopen_s(&bf, bglPath, "rb") != 0 || !bf) return false;
            uint8_t hdr[56] = {};
            if (fread(hdr, 1, sizeof(hdr), bf) != sizeof(hdr) ||
                read_le<uint16_t>(&hdr[0]) != 0x0201 || read_le<uint16_t>(&hdr[2]) != 0x1992) {
                fclose(bf);
                return false;
            }
            uint32_t hdrSz = read_le<uint32_t>(&hdr[4]);
            uint32_t secCt = read_le<uint32_t>(&hdr[0x14]);
            bool isNear = false;
            for (uint32_t si = 0; si < secCt && si < 16 && !isNear; ++si) {
                uint8_t sh[20] = {};
                if (_fseeki64(bf, static_cast<long long>(hdrSz) + static_cast<long long>(si) * 20, SEEK_SET) != 0) break;
                if (fread(sh, 1, 20, bf) != 20) break;
                uint32_t secType = read_le<uint32_t>(&sh[0]);
                uint32_t subOff  = read_le<uint32_t>(&sh[12]);
                if (secType == 0x25 || secType == 0x03) {
                    uint8_t qh[16] = {};
                    if (_fseeki64(bf, subOff, SEEK_SET) == 0 && fread(qh, 1, 16, bf) == 16) {
                        uint32_t recOff  = read_le<uint32_t>(&qh[8]);
                        uint32_t recSize = read_le<uint32_t>(&qh[12]);
                        if (recSize >= 24 && _fseeki64(bf, recOff, SEEK_SET) == 0) {
                            uint8_t rec[24] = {};
                            if (fread(rec, 1, 24, bf) == 24) {
                                int offLon = (secType == 0x25) ? 4 : 12;
                                int offLat = (secType == 0x25) ? 8 : 16;
                                double bLon = bgl_lon_to_deg(read_le<int32_t>(&rec[offLon]));
                                double bLat = bgl_lat_to_deg(read_le<int32_t>(&rec[offLat]));
                                if (fabs(bLat - latDeg) < 1.2 && fabs(bLon - lonDeg) < 1.5) isNear = true;
                            }
                        }
                    }
                }
            }
            fclose(bf);
            return isNear;
        };
        auto loadRegionalPack = [&](const char* packName) {
            char pat[MAX_PATH] = {};
            _snprintf_s(pat, sizeof(pat), _TRUNCATE, "%s\\Scenery\\%s\\scenery\\*.bgl", fsxRoot, packName);
            WIN32_FIND_DATAA fd = {};
            HANDLE hFind = FindFirstFileA(pat, &fd);
            if (hFind != INVALID_HANDLE_VALUE) {
                do {
                    if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
                    char fp[MAX_PATH] = {};
                    _snprintf_s(fp, sizeof(fp), _TRUNCATE, "%s\\Scenery\\%s\\scenery\\%s", fsxRoot, packName, fd.cFileName);
                    if (!g_loadedRegionFiles.count(fp) && bglNearRegion(fp)) {
                        loadOnce(fp, [](const char* bgl) {
                            Terrain_LoadBGLAirports(bgl);
                            append_obx_objects_from_file(bgl, true);
                        });
                    }
                } while (FindNextFileA(hFind, &fd));
                FindClose(hFind);
            }
        };
        // Europe
        if (latDeg >= 25.0 && latDeg <= 72.0 && lonDeg >= -30.0 && lonDeg <= 60.0) {
            if (lonDeg < 22.5) loadRegionalPack("EURW");
            if (lonDeg >= 15.0) loadRegionalPack("EURE");
        }
        // North America
        if (latDeg >= 15.0 && latDeg <= 83.0 && lonDeg >= -172.0 && lonDeg <= -50.0) {
            if (lonDeg < -105.0) loadRegionalPack("NAMW");
            if (lonDeg >= -115.0 && lonDeg < -80.0) loadRegionalPack("NAMC");
            if (lonDeg >= -90.0) loadRegionalPack("NAME");
        }
        // South America
        if (latDeg >= -58.0 && latDeg <= 18.0 && lonDeg >= -92.0 && lonDeg <= -30.0) {
            loadRegionalPack("SAME");
        }
        // Africa
        if (latDeg >= -36.0 && latDeg <= 38.0 && lonDeg >= -20.0 && lonDeg <= 56.0) {
            loadRegionalPack("AFRI");
        }
        // Asia
        if (latDeg >= -12.0 && latDeg <= 78.0 && lonDeg >= 40.0 && lonDeg <= 180.0) {
            loadRegionalPack("ASIA");
        }
        // Australia
        if (latDeg >= -48.0 && latDeg <= -8.0 && lonDeg >= 110.0 && lonDeg <= 160.0) {
            loadRegionalPack("AUST");
        }
        // Oceania
        if (latDeg >= -50.0 && latDeg <= 25.0 && (lonDeg >= 130.0 || lonDeg <= -120.0)) {
            loadRegionalPack("OCEN");
        }
    }
    return 0;
}

static bool probe_apx_for_icao(const char* bglPath, const char* targetIcao, double& outLat, double& outLon) {
    FILE* f = nullptr;
    if (fopen_s(&f, bglPath, "rb") != 0 || !f) return false;
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize < 56) { fclose(f); return false; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    if (fread(data.data(), 1, data.size(), f) != data.size()) { fclose(f); return false; }
    fclose(f);

    if (read_le<uint16_t>(&data[0]) != 0x0201 || read_le<uint16_t>(&data[2]) != 0x1992) return false;
    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCt = read_le<uint32_t>(&data[0x14]);
    if (hdrSz + secCt * 20 > data.size()) return false;

    for (uint32_t i = 0; i < secCt; ++i) {
        const size_t sh = hdrSz + i * 20;
        if (read_le<uint32_t>(&data[sh]) != 0x03) continue;
        uint32_t subCount = read_le<uint32_t>(&data[sh + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sh + 12]);
        for (uint32_t s = 0; s < subCount; ++s) {
            const size_t qh = subOff + s * 16;
            if (qh + 16 > data.size()) break;
            uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
            uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
            size_t pos = recOff;
            size_t end = (recOff + recSize <= data.size()) ? (recOff + recSize) : data.size();
            while (pos + 6 <= end) {
                uint16_t rid   = read_le<uint16_t>(&data[pos]);
                uint32_t rsize = read_le<uint32_t>(&data[pos + 2]);
                if (rsize < 6 || pos + rsize > end) break;
                if ((rid == 0x003c || rid == 0x0003) && rsize >= 0x38) {
                    char icao[8] = {};
                    decode_icao(read_le<uint32_t>(&data[pos + 0x28]), icao);
                    if (_stricmp(icao, targetIcao) == 0) {
                        outLon = bgl_lon_to_deg(read_le<int32_t>(&data[pos + 0x0c]));
                        outLat = bgl_lat_to_deg(read_le<int32_t>(&data[pos + 0x10]));
                        return true;
                    }
                }
                pos += rsize;
            }
        }
    }
    return false;
}

// Ordinal 47: Search all worldwide Scenery\XXXX\scenery\APX*.bgl for any ICAO and load its region
int __cdecl Terrain_FindAirportByICAO(const char* fsxRoot, const char* icao, FSX_BGLAirport* outAirport) {
    if (!g_terrainInitialized || !fsxRoot || !*fsxRoot || !icao || !*icao || !outAirport) return -1;

    for (const auto& ap : g_airports) {
        if (_stricmp(ap.icao, icao) == 0) {
            *outAirport = ap;
            return 0;
        }
    }

    for (int fc = 0; fc < 12; ++fc) {
        for (int fr = 0; fr < 8; ++fr) {
            char pat[MAX_PATH] = {};
            _snprintf_s(pat, sizeof(pat), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\APX*.bgl", fsxRoot, fc, fr);
            WIN32_FIND_DATAA fd = {};
            HANDLE hFind = FindFirstFileA(pat, &fd);
            if (hFind == INVALID_HANDLE_VALUE) continue;
            do {
                char bglPath[MAX_PATH] = {};
                _snprintf_s(bglPath, sizeof(bglPath), _TRUNCATE, "%s\\Scenery\\%02d%02d\\scenery\\%s", fsxRoot, fc, fr, fd.cFileName);
                double fLat = 0.0, fLon = 0.0;
                if (probe_apx_for_icao(bglPath, icao, fLat, fLon)) {
                    FindClose(hFind);
                    Terrain_LoadRegionAt(fsxRoot, fLat, fLon);
                    for (const auto& ap : g_airports) {
                        if (_stricmp(ap.icao, icao) == 0) {
                            *outAirport = ap;
                            return 0;
                        }
                    }
                    return -1;
                }
            } while (FindNextFileA(hFind, &fd));
            FindClose(hFind);
        }
    }
    return -1;
}

static double nav_wrap360(double deg) {
    deg = fmod(deg, 360.0);
    if (deg < 0.0) deg += 360.0;
    return deg;
}

static double nav_wrap180(double deg) {
    deg = nav_wrap360(deg);
    if (deg > 180.0) deg -= 360.0;
    return deg;
}

static void nav_bearing_and_dist_nm(double lat1, double lon1, double lat2, double lon2,
                                    double& outDistNm, double& outTrueBearingDeg) {
    const double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double kRad2Deg = 180.0 / 3.14159265358979323846;
    const double p1 = lat1 * kDeg2Rad, p2 = lat2 * kDeg2Rad;
    const double dLat = (lat2 - lat1) * kDeg2Rad;
    const double dLon = (lon2 - lon1) * kDeg2Rad;
    const double a = sin(dLat * 0.5) * sin(dLat * 0.5) + cos(p1) * cos(p2) * sin(dLon * 0.5) * sin(dLon * 0.5);
    const double c = 2.0 * atan2(sqrt(a), sqrt(a < 1.0 ? 1.0 - a : 0.0));
    outDistNm = (6371000.0 * c) / 1852.0;
    const double y = sin(dLon) * cos(p2);
    const double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dLon);
    outTrueBearingDeg = nav_wrap360(atan2(y, x) * kRad2Deg);
}

// Ordinal 58: Parse FSX NVX*.bgl for VOR/VORDME/TACAN (0x13) and NDB (0x17)
int __cdecl Terrain_LoadNVXBGL(const char* bglPath) {
    if (!g_terrainInitialized || !bglPath || !*bglPath) return -1;
    std::string key(bglPath);
    if (g_loadedNavBgls.count(key)) return static_cast<int>(g_navaids.size());

    FILE* f = nullptr;
    if (fopen_s(&f, bglPath, "rb") != 0 || !f) return -1;
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize < 56) { fclose(f); return -1; }
    std::vector<uint8_t> data(static_cast<size_t>(fsize));
    if (fread(data.data(), 1, data.size(), f) != data.size()) { fclose(f); return -1; }
    fclose(f);

    if (read_le<uint16_t>(&data[0]) != 0x0201 || read_le<uint16_t>(&data[2]) != 0x1992) return -1;
    uint32_t hdrSz = read_le<uint32_t>(&data[4]);
    uint32_t secCt = read_le<uint32_t>(&data[0x14]);
    if (hdrSz + secCt * 20 > data.size()) return -1;
    g_loadedNavBgls.insert(key);

    for (uint32_t i = 0; i < secCt; ++i) {
        const size_t sh = hdrSz + i * 20;
        uint32_t secType  = read_le<uint32_t>(&data[sh]);
        uint32_t subCount = read_le<uint32_t>(&data[sh + 8]);
        uint32_t subOff   = read_le<uint32_t>(&data[sh + 12]);
        if (secType != 0x13 && secType != 0x17) continue;

        for (uint32_t s = 0; s < subCount; ++s) {
            const size_t qh = subOff + s * 16;
            if (qh + 16 > data.size()) break;
            uint32_t recOff  = read_le<uint32_t>(&data[qh + 8]);
            uint32_t recSize = read_le<uint32_t>(&data[qh + 12]);
            size_t pos = recOff;
            size_t end = (recOff + recSize <= data.size()) ? (recOff + recSize) : data.size();
            while (pos + 6 <= end) {
                uint16_t rid   = read_le<uint16_t>(&data[pos]);
                uint32_t rsize = read_le<uint32_t>(&data[pos + 2]);
                if (rsize < 6 || pos + rsize > end) break;
                if ((rid == 0x0013 || rid == 0x0017) && rsize >= 40) {
                    FSX_BGLNavaid nav = {};
                    uint8_t ntype = data[pos + 6];
                    uint8_t flags = data[pos + 7];
                    nav.lonDeg    = bgl_lon_to_deg(read_le<int32_t>(&data[pos + 8]));
                    nav.latDeg    = bgl_lat_to_deg(read_le<int32_t>(&data[pos + 12]));
                    nav.altMeters = static_cast<float>(read_le<int32_t>(&data[pos + 16])) / 1000.0f;
                    nav.freqKhz   = static_cast<float>(read_le<uint32_t>(&data[pos + 20])) / 1000.0f;
                    nav.rangeNm   = read_le<float>(&data[pos + 24]) / 1852.0f;
                    float mv      = read_le<float>(&data[pos + 28]);
                    if (mv > 180.0f) mv -= 360.0f;
                    nav.magVarDeg = mv;
                    decode_icao(read_le<uint32_t>(&data[pos + 32]), nav.ident);

                    if (rid == 0x0017) {
                        nav.type = 7; // NDB
                    } else {
                        nav.hasDme = (flags & 0x01u) ? 1 : 0;
                        nav.type   = (ntype == 4) ? 6 : (nav.hasDme ? ((flags & 0x02u) ? 5 : 2) : 1);
                    }

                    size_t sub = pos + 40;
                    size_t rEnd = pos + rsize;
                    while (sub + 6 <= rEnd) {
                        uint16_t srid = read_le<uint16_t>(&data[sub]);
                        uint32_t ssz  = read_le<uint32_t>(&data[sub + 2]);
                        if (ssz < 6 || sub + ssz > rEnd) break;
                        if (srid == 0x0016 && ssz >= 24) {
                            nav.hasDme = 1;
                            if (nav.type == 1) nav.type = 2;
                        } else if (srid == 0x0019 && ssz > 6) {
                            size_t nlen = ssz - 6;
                            if (nlen > 31) nlen = 31;
                            for (size_t c = 0; c < nlen && data[sub + 6 + c] != 0; ++c) {
                                nav.name[c] = static_cast<char>(data[sub + 6 + c]);
                            }
                        }
                        sub += ssz;
                    }
                    if (nav.ident[0] && nav.freqKhz > 0.0f) g_navaids.push_back(nav);
                }
                pos += rsize;
            }
        }
    }
    return static_cast<int>(g_navaids.size());
}

int32_t __cdecl Terrain_GetNavaidCount(void) { return static_cast<int32_t>(g_navaids.size()); }
int __cdecl Terrain_GetNavaid(int32_t index, FSX_BGLNavaid* outNavaid) {
    if (!outNavaid || index < 0 || static_cast<size_t>(index) >= g_navaids.size()) return -1;
    *outNavaid = g_navaids[static_cast<size_t>(index)];
    return 0;
}

int32_t __cdecl Terrain_GetComFreqCount(void) { return static_cast<int32_t>(g_comFreqs.size()); }
int __cdecl Terrain_GetComFreq(int32_t index, FSX_BGLComFreq* outCom) {
    if (!outCom || index < 0 || static_cast<size_t>(index) >= g_comFreqs.size()) return -1;
    *outCom = g_comFreqs[static_cast<size_t>(index)];
    return 0;
}

int __cdecl Terrain_FindNearestNavaidByFreq(double latDeg, double lonDeg, float freqKhz, int isNdb, FSX_BGLNavaid* outNavaid) {
    if (!g_terrainInitialized || !outNavaid || freqKhz <= 0.0f) return -1;
    double bestDist = 1e9;
    int bestIdx = -1;
    const float tol = isNdb ? 0.6f : 15.0f;
    for (size_t i = 0; i < g_navaids.size(); ++i) {
        const auto& n = g_navaids[i];
        if (isNdb ? (n.type != 7) : (n.type == 7 || n.type == 8)) continue;
        if (fabsf(n.freqKhz - freqKhz) > tol) continue;
        double distNm = 0.0, brg = 0.0;
        nav_bearing_and_dist_nm(latDeg, lonDeg, n.latDeg, n.lonDeg, distNm, brg);
        double maxRng = (n.rangeNm > 10.0f) ? static_cast<double>(n.rangeNm) : 45.0;
        if (distNm <= maxRng && distNm < bestDist) {
            bestDist = distNm;
            bestIdx = static_cast<int>(i);
        }
    }
    if (bestIdx < 0) return -1;
    *outNavaid = g_navaids[static_cast<size_t>(bestIdx)];
    return 0;
}

int __cdecl Terrain_ComputeNavReceiver(double acLatDeg, double acLonDeg, double acAltMeters,
                                       float freqKhz, float obsDeg, int isNdb, FSX_NavRadioState* outState) {
    if (!outState) return -1;
    memset(outState, 0, sizeof(*outState));
    FSX_BGLNavaid nav = {};
    if (Terrain_FindNearestNavaidByFreq(acLatDeg, acLonDeg, freqKhz, isNdb, &nav) != 0) return -1;

    double distNm = 0.0, brgToTrue = 0.0;
    nav_bearing_and_dist_nm(acLatDeg, acLonDeg, nav.latDeg, nav.lonDeg, distNm, brgToTrue);
    const double radialTrue = nav_wrap360(brgToTrue + 180.0);
    const double radialMag  = nav_wrap360(radialTrue - nav.magVarDeg);
    const double brgToMag   = nav_wrap360(brgToTrue - nav.magVarDeg);

    outState->tuned      = 1;
    outState->hasDme     = nav.hasDme;
    outState->hasGs      = nav.hasGs;
    outState->radialDeg  = static_cast<float>(radialMag);
    outState->bearingDeg = static_cast<float>(brgToMag);
    _snprintf_s(outState->ident, sizeof(outState->ident), _TRUNCATE, "%s", nav.ident);
    _snprintf_s(outState->name,  sizeof(outState->name),  _TRUNCATE, "%s", nav.name);

    const double dAltNm = (acAltMeters - nav.altMeters) / 1852.0;
    outState->dmeNm = static_cast<float>(sqrt(distNm * distNm + dAltNm * dAltNm));

    if (nav.type == 6) {
        // ILS localizer (+/- 2.5 deg full-scale) + glideslope (+/- 0.7 deg full-scale)
        outState->toFrom = 1;
        const double locErr = nav_wrap180(brgToTrue - nav.locHeadingDeg);
        double cdi = locErr / 2.5;
        if (cdi < -1.0) cdi = -1.0; else if (cdi > 1.0) cdi = 1.0;
        outState->cdiDeflection = static_cast<float>(cdi);
        if (nav.hasGs) {
            double gsDistNm = 0.0, gsBrg = 0.0;
            nav_bearing_and_dist_nm(acLatDeg, acLonDeg, nav.gsLatDeg, nav.gsLonDeg, gsDistNm, gsBrg);
            const double gsHorizM = gsDistNm * 1852.0;
            const double actDeg = atan2(acAltMeters - nav.gsAltMeters, gsHorizM > 1.0 ? gsHorizM : 1.0) * (180.0 / 3.14159265358979323846);
            double gsErr = (nav.gsPitchDeg - actDeg) / 0.7;
            if (gsErr < -1.0) gsErr = -1.0; else if (gsErr > 1.0) gsErr = 1.0;
            outState->gsDeflection = static_cast<float>(gsErr);
        }
    } else if (nav.type != 7) {
        // VOR / VORDME / VORTAC (+/- 10 deg full-scale)
        const double toErr = nav_wrap180(brgToMag - obsDeg);
        if (fabs(toErr) <= 90.0) {
            outState->toFrom = 1; // TO
            double cdi = toErr / 10.0;
            if (cdi < -1.0) cdi = -1.0; else if (cdi > 1.0) cdi = 1.0;
            outState->cdiDeflection = static_cast<float>(cdi);
        } else {
            outState->toFrom = 2; // FROM
            const double fromErr = nav_wrap180(obsDeg - radialMag);
            double cdi = fromErr / 10.0;
            if (cdi < -1.0) cdi = -1.0; else if (cdi > 1.0) cdi = 1.0;
            outState->cdiDeflection = static_cast<float>(cdi);
        }
    }
    return 0;
}

// Ordinal 66: Index an FSX Resample photoreal imagery BGL (0x6E + 0x8C..0x98).
int __cdecl Terrain_LoadPhotorealBGL(const char* bglPath) {
    if (!bglPath || !*bglPath) return -1;
    std::lock_guard<std::mutex> lock(g_photoMutex);
    return g_photoDb.loadBgl(bglPath);
}

// Ordinal 67: Total unique indexed photoreal tiles across all loaded imagery BGLs.
int32_t __cdecl Terrain_GetPhotorealTileCount(void) {
    std::lock_guard<std::mutex> lock(g_photoMutex);
    return static_cast<int32_t>(g_photoDb.tileCount());
}

// Ordinal 68: Find highest-resolution photoreal imagery tile covering (latDeg, lonDeg).
// outBounds4 receives {lat0, lat1, lon0, lon1} in degrees. Returns 0 if found, -1 otherwise.
int __cdecl Terrain_FindPhotorealTileAt(double latDeg, double lonDeg, int month1to12, int32_t wantNight,
                                       int32_t* outLevel, double* outBounds4, uint32_t* outFileOff, uint32_t* outDataSize) {
    std::lock_guard<std::mutex> lock(g_photoMutex);
    const auto* t = g_photoDb.findBestTileAt(latDeg, lonDeg, month1to12, wantNight != 0);
    if (!t) return -1;
    if (outLevel) *outLevel = t->level;
    if (outBounds4) {
        outBounds4[0] = t->lat0;
        outBounds4[1] = t->lat1;
        outBounds4[2] = t->lon0;
        outBounds4[3] = t->lon1;
    }
    if (outFileOff) *outFileOff = t->fileOffset;
    if (outDataSize) *outDataSize = t->dataSize;
    return 0;
}

// Ordinal 69: Decode the best photoreal imagery tile covering (latDeg, lonDeg) into 256x256 RGBA8 pixels.
// outRgba256x256 must point to at least 256*256*4 = 262144 bytes. Returns 0 on success, -1 otherwise.
int __cdecl Terrain_DecodePhotorealTileRGBA(double latDeg, double lonDeg, int month1to12, int32_t wantNight,
                                             uint8_t* outRgba256x256, int32_t* outLevel, double* outBounds4) {
    if (!outRgba256x256) return -1;
    openfsx::terrain::PhotorealTileEntry copy;
    {
        std::lock_guard<std::mutex> lock(g_photoMutex);
        const auto* t = g_photoDb.findBestTileAt(latDeg, lonDeg, month1to12, wantNight != 0);
        if (!t) return -1;
        copy = *t;
        if (!g_photoDb.decodeTileRGBA(copy, outRgba256x256)) return -1;
    }
    if (outLevel) *outLevel = copy.level;
    if (outBounds4) {
        outBounds4[0] = copy.lat0;
        outBounds4[1] = copy.lat1;
        outBounds4[2] = copy.lon0;
        outBounds4[3] = copy.lon1;
    }
    return 0;
}

struct FSX_PhotoLeaf {
    int32_t dayIndex;
    int32_t nightIndex;
    int32_t level;
    int32_t pad;
    double  lat0, lat1, lon0, lon1;
};

// Ordinal 70: Query a gap-free, non-overlapping concentric quadtree LOD partition of photoreal tiles
// covering [centerLat, centerLon] +/- radiusM. Returns the number of leaves written.
int32_t __cdecl Terrain_QueryPhotorealLeaves(double centerLat, double centerLon, double radiusM, int month1to12,
                                             FSX_PhotoLeaf* outLeaves, int32_t maxLeaves) {
    if (!outLeaves || maxLeaves <= 0) return 0;
    std::vector<openfsx::terrain::PhotorealDatabase::LeafRef> refs;
    {
        std::lock_guard<std::mutex> lock(g_photoMutex);
        g_photoDb.collectQuadtreeLeaves(centerLat, centerLon, radiusM, month1to12, refs, maxLeaves);
    }
    const int32_t count = static_cast<int32_t>(refs.size());
    for (int32_t i = 0; i < count; ++i) {
        outLeaves[i].dayIndex   = refs[i].dayIndex;
        outLeaves[i].nightIndex = refs[i].nightIndex;
        outLeaves[i].level      = refs[i].level;
        outLeaves[i].pad        = 0;
        outLeaves[i].lat0       = refs[i].lat0;
        outLeaves[i].lat1       = refs[i].lat1;
        outLeaves[i].lon0       = refs[i].lon0;
        outLeaves[i].lon1       = refs[i].lon1;
    }
    return count;
}

// Ordinal 71: Decode a specific indexed photoreal tile (from ordinal 70) into 256x256 RGBA8 pixels.
// Returns 0 on success, -1 on failure.
int __cdecl Terrain_DecodePhotorealByIndex(int32_t tileIndex, uint8_t* outRgba256x256) {
    if (!outRgba256x256 || tileIndex < 0) return -1;
    std::lock_guard<std::mutex> lock(g_photoMutex);
    return g_photoDb.decodeTileByIndex(tileIndex, outRgba256x256) ? 0 : -1;
}

} // extern "C"
