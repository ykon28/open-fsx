#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <unordered_map>
#include <mutex>

// Clean-room FSX SP2 binary .spb & Autogen\default.xml parser for 1-to-1 autogen resolution:
//  - Autogen\Materials.spb         : Material & Material-Regionalization GUID -> DDS texture name
//  - Autogen\RoofDescriptions.spb  : Roof GUID -> roofs.bgl MDLX GUID + Material GUID + (uOff, vOff)
//  - Autogen\AutogenDescriptions.spb: Vegetation Grouping / Regionalization -> vegetation.bgl MDLX GUIDs + scale + season
//  - Autogen\default.xml           : Legacy FS9/FSX AGN2 LibraryObject Class GUID -> LibraryObject MDLX GUIDs

namespace fsx_agn {

inline uint32_t read_u32_le(const uint8_t* p) {
    uint32_t v = 0;
    memcpy(&v, p, 4);
    return v;
}

inline int32_t read_i32_le(const uint8_t* p) {
    int32_t v = 0;
    memcpy(&v, p, 4);
    return v;
}

inline float read_f32_le(const uint8_t* p) {
    float v = 0.0f;
    memcpy(&v, p, 4);
    return v;
}

inline std::string guid16_to_key(const uint8_t g[16]) {
    return std::string(reinterpret_cast<const char*>(g), 16);
}

inline bool is_zero_guid(const uint8_t g[16]) {
    for (int i = 0; i < 16; ++i) if (g[i] != 0) return false;
    return true;
}

inline bool parse_guid_str_le(const char* s, uint8_t out[16]) {
    if (!s) return false;
    while (*s == ' ' || *s == '\t' || *s == '{') ++s;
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

// Convert FSX AGN2 / default.xml 16-byte binary (4x u32 LE -> hex32) & reverse
inline std::string guid16_to_fs9_hex(const uint8_t g[16]) {
    uint32_t u[4];
    memcpy(u, g, 16);
    char buf[40] = {};
    _snprintf_s(buf, sizeof(buf), _TRUNCATE, "%08x%08x%08x%08x", u[0], u[1], u[2], u[3]);
    return std::string(buf);
}

inline bool parse_fs9_hex_to_guid16(const char* hex32, uint8_t out[16]) {
    if (!hex32 || strlen(hex32) < 32) return false;
    uint32_t u[4] = {};
    if (sscanf_s(hex32, "%8x%8x%8x%8x", &u[0], &u[1], &u[2], &u[3]) != 4) return false;
    memcpy(out, u, 16);
    return true;
}

struct SpbSymbol {
    uint8_t guid[16];
    int32_t fixedLen;
};

struct SpbNode {
    uint32_t tag = 0;
    enum Kind { SET, STR, FIXED, RAW } kind = RAW;
    std::string strVal;
    std::vector<uint8_t> bytes;
    std::vector<SpbNode> children;
};

inline bool is_ascii_cstr(const uint8_t* p, uint32_t sz) {
    if (sz == 0 || p[sz - 1] != 0) return false;
    for (uint32_t i = 0; i + 1 < sz; ++i) {
        if (p[i] < 0x20 || p[i] >= 0x7f) return false;
    }
    return true;
}

inline bool parse_spb_range(const uint8_t* data, size_t pos, size_t end,
                            const std::vector<SpbSymbol>& syms, std::vector<SpbNode>& out) {
    while (pos + 4 <= end) {
        uint32_t tag = read_u32_le(data + pos);
        pos += 4;
        if (tag == 0) continue;
        if (tag > syms.size()) return false;
        const SpbSymbol& sym = syms[tag - 1];
        SpbNode node;
        node.tag = tag;
        if (sym.fixedLen > 0) {
            size_t fl = static_cast<size_t>(sym.fixedLen);
            if (pos + fl > end) return false;
            node.kind = SpbNode::FIXED;
            node.bytes.assign(data + pos, data + pos + fl);
            pos += fl;
        } else {
            if (pos + 4 > end) return false;
            uint32_t sz = read_u32_le(data + pos);
            pos += 4;
            if (pos + sz > end) return false;
            if (is_ascii_cstr(data + pos, sz)) {
                node.kind = SpbNode::STR;
                node.strVal.assign(reinterpret_cast<const char*>(data + pos), sz > 0 ? sz - 1 : 0);
            } else if (sz >= 8) {
                std::vector<SpbNode> kids;
                if (parse_spb_range(data, pos, pos + sz, syms, kids) && !kids.empty()) {
                    node.kind = SpbNode::SET;
                    node.children = std::move(kids);
                } else {
                    node.kind = SpbNode::RAW;
                    node.bytes.assign(data + pos, data + pos + sz);
                }
            } else {
                node.kind = SpbNode::RAW;
                node.bytes.assign(data + pos, data + pos + sz);
            }
            pos += sz;
        }
        out.push_back(std::move(node));
    }
    return pos == end;
}

inline bool load_spb_file(const char* path, std::vector<SpbSymbol>& outSyms, SpbNode& outRoot) {
    FILE* fp = nullptr;
    if (!path || fopen_s(&fp, path, "rb") != 0 || !fp) return false;
    fseek(fp, 0, SEEK_END);
    long fsz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsz < 0x38 || fsz > 16 * 1024 * 1024) { fclose(fp); return false; }
    std::vector<uint8_t> buf(static_cast<size_t>(fsz));
    if (fread(buf.data(), 1, buf.size(), fp) != buf.size()) { fclose(fp); return false; }
    fclose(fp);

    if (read_u32_le(buf.data()) != 0x0010ebacu) return false;

    size_t rootOff = 0;
    size_t scanEnd = (buf.size() < 0x4000) ? buf.size() : 0x4000;
    for (size_t off = 0x2a; off + 8 <= scanEnd; off += 2) {
        if (read_u32_le(&buf[off]) == 1u && off + 8u + read_u32_le(&buf[off + 4]) == buf.size()) {
            rootOff = off;
            break;
        }
    }
    if (rootOff < 0x2a || (rootOff - 0x2a) % 20 != 0) return false;

    outSyms.clear();
    for (size_t p = 0x2a; p < rootOff; p += 20) {
        SpbSymbol s = {};
        memcpy(s.guid, &buf[p], 16);
        s.fixedLen = read_i32_le(&buf[p + 16]);
        outSyms.push_back(s);
    }

    std::vector<SpbNode> roots;
    if (!parse_spb_range(buf.data(), rootOff, buf.size(), outSyms, roots) || roots.empty()) {
        return false;
    }
    outRoot = std::move(roots[0]);
    return true;
}

struct VegModelVariant {
    int32_t season = -1; // -1 = default, 0..4 seasonal override
    std::string mdlGuidKey;
};

struct VegModelEntry {
    float minScale = 0.85f;
    float maxScale = 1.15f;
    std::vector<VegModelVariant> variants;
};

struct WeightedRef {
    std::string targetKey;
    float weight = 1.0f;
};

struct GroupingOrReg {
    bool isReg = false;
    std::vector<WeightedRef> directRefs;
    std::unordered_map<int32_t, std::vector<WeightedRef>> regRefs; // key: regionId or -1 default
};

struct VegResolvedChoice {
    uint8_t mdlGuid[16];
    float minScale;
    float maxScale;
    float weight;
};

struct RoofEntryData {
    uint8_t mdlGuid[16];
    std::string matKey;
    float uOff = 0.0f;
    float vOff = 0.0f;
};

struct MaterialEntryData {
    std::string texDay;
    std::string texNight;
};

struct AutogenDatabase {
    std::mutex mtx;
    bool loaded = false;

    // Materials.spb
    std::unordered_map<std::string, MaterialEntryData> materials;
    std::unordered_map<std::string, std::unordered_map<int32_t, std::string>> matRegs;
    std::unordered_map<std::string, std::string> matDirect;

    // RoofDescriptions.spb
    std::unordered_map<std::string, RoofEntryData> roofEntries;
    std::unordered_map<std::string, GroupingOrReg> roofGroups;

    // AutogenDescriptions.spb
    std::unordered_map<std::string, VegModelEntry> vegModels;
    std::unordered_map<std::string, GroupingOrReg> vegGroups;

    // default.xml: key = "X:" + fs9hex (region code uppercase or "*" wildcard) -> list of 16-byte MDLG keys
    std::unordered_map<std::string, std::vector<std::string>> defXmlByRegAndClass;
    std::unordered_map<std::string, std::vector<std::string>> defXmlByClass;

    void ensureLoaded(const char* fsxRoot) {
        std::lock_guard<std::mutex> lock(mtx);
        if (loaded || !fsxRoot || !*fsxRoot) return;
        loaded = true;
        loadMaterials(fsxRoot);
        loadRoofDescriptions(fsxRoot);
        loadAutogenDescriptions(fsxRoot);
        loadDefaultXml(fsxRoot);
    }

    void loadMaterials(const char* fsxRoot) {
        char path[512] = {};
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Autogen\\Materials.spb", fsxRoot);
        std::vector<SpbSymbol> syms;
        SpbNode root;
        if (!load_spb_file(path, syms, root)) return;

        auto findSymTag = [&](uint32_t prefix32) -> uint32_t {
            for (size_t i = 0; i < syms.size(); ++i) {
                uint32_t d1 = read_u32_le(syms[i].guid);
                if (d1 == prefix32) return static_cast<uint32_t>(i + 1);
            }
            return 0;
        };
        uint32_t tDiffuse = findSymTag(0x5d71f301u);
        uint32_t tEmissive = findSymTag(0xb9319660u);
        uint32_t tSrcFile = findSymTag(0xe714febau);
        uint32_t tGuidStr = findSymTag(0xd3a57fc5u);
        uint32_t tRegEntry = findSymTag(0x7305be03u); // wait check both fixed GUID & str
        (void)tRegEntry;

        for (const auto& s : root.children) {
            if (s.kind != SpbNode::SET) continue;
            for (const auto& item : s.children) {
                if (item.kind != SpbNode::SET) continue;
                uint8_t itemGuid[16] = {};
                bool hasGuid = false;
                MaterialEntryData md;
                std::unordered_map<int32_t, std::string> rmap;
                for (const auto& ch : item.children) {
                    if ((ch.tag == 4 || ch.tag == tGuidStr) && ch.kind == SpbNode::STR) {
                        hasGuid = parse_guid_str_le(ch.strVal.c_str(), itemGuid);
                    } else if (ch.tag == 10 && ch.kind == SpbNode::SET) {
                        for (const auto& mch : ch.children) {
                            if ((mch.tag == 15 || mch.tag == tDiffuse) && mch.kind == SpbNode::SET) {
                                for (const auto& x : mch.children) {
                                    if ((x.tag == 6 || x.tag == tSrcFile) && x.kind == SpbNode::STR) md.texDay = x.strVal;
                                }
                            } else if ((mch.tag == 23 || mch.tag == tEmissive) && mch.kind == SpbNode::SET) {
                                for (const auto& x : mch.children) {
                                    if ((x.tag == 6 || x.tag == tSrcFile) && x.kind == SpbNode::STR) md.texNight = x.strVal;
                                }
                            }
                        }
                    } else if (ch.tag == 33 && ch.kind == SpbNode::SET) {
                        int32_t rid = -1;
                        std::string tgt;
                        for (const auto& x : ch.children) {
                            if (x.tag == 34 && x.kind == SpbNode::FIXED && x.bytes.size() == 4) {
                                rid = read_i32_le(x.bytes.data());
                            } else if (x.tag == 30 && x.kind == SpbNode::SET) {
                                for (const auto& y : x.children) {
                                    if (y.tag == 31 && y.kind == SpbNode::FIXED && y.bytes.size() == 16) {
                                        tgt = guid16_to_key(y.bytes.data());
                                    }
                                }
                            }
                        }
                        if (!tgt.empty()) rmap[rid] = tgt;
                    } else if (ch.tag == 37 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 16) {
                        matDirect[guid16_to_key(itemGuid)] = guid16_to_key(ch.bytes.data());
                    }
                }
                if (hasGuid) {
                    std::string k = guid16_to_key(itemGuid);
                    if (!md.texDay.empty()) materials[k] = std::move(md);
                    if (!rmap.empty()) matRegs[k] = std::move(rmap);
                }
            }
        }
    }

    void loadRoofDescriptions(const char* fsxRoot) {
        char path[512] = {};
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Autogen\\RoofDescriptions.spb", fsxRoot);
        std::vector<SpbSymbol> syms;
        SpbNode root;
        if (!load_spb_file(path, syms, root)) return;

        for (const auto& s : root.children) {
            if (s.kind != SpbNode::SET) continue;
            if (s.tag == 7) {
                for (const auto& item : s.children) {
                    if (item.kind != SpbNode::SET) continue;
                    uint8_t itemGuid[16] = {};
                    bool hasGuid = false;
                    RoofEntryData re = {};
                    for (const auto& ch : item.children) {
                        if (ch.tag == 4 && ch.kind == SpbNode::STR) hasGuid = parse_guid_str_le(ch.strVal.c_str(), itemGuid);
                        else if (ch.tag == 10 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 16) memcpy(re.mdlGuid, ch.bytes.data(), 16);
                        else if (ch.tag == 11 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 16) re.matKey = guid16_to_key(ch.bytes.data());
                        else if (ch.tag == 12 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 8) {
                            re.uOff = read_f32_le(ch.bytes.data());
                            re.vOff = read_f32_le(ch.bytes.data() + 4);
                        }
                    }
                    if (hasGuid) roofEntries[guid16_to_key(itemGuid)] = std::move(re);
                }
            } else if (s.tag == 14) {
                for (const auto& item : s.children) {
                    if (item.kind != SpbNode::SET) continue;
                    uint8_t itemGuid[16] = {};
                    bool hasGuid = false;
                    GroupingOrReg gr;
                    auto parseRefSet = [](const SpbNode& setNode, std::vector<WeightedRef>& outVec) {
                        WeightedRef wr;
                        for (const auto& rc : setNode.children) {
                            if (rc.tag == 17 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 16) wr.targetKey = guid16_to_key(rc.bytes.data());
                            else if (rc.tag == 18 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 4) wr.weight = read_f32_le(rc.bytes.data());
                        }
                        if (!wr.targetKey.empty()) outVec.push_back(std::move(wr));
                    };
                    for (const auto& ch : item.children) {
                        if (ch.tag == 4 && ch.kind == SpbNode::STR) hasGuid = parse_guid_str_le(ch.strVal.c_str(), itemGuid);
                        else if (ch.tag == 16 && ch.kind == SpbNode::SET) parseRefSet(ch, gr.directRefs);
                        else if (ch.tag == 20 && ch.kind == SpbNode::SET) {
                            gr.isReg = true;
                            int32_t rid = -1;
                            std::vector<WeightedRef> vec;
                            for (const auto& rc : ch.children) {
                                if (rc.tag == 21 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 4) rid = read_i32_le(rc.bytes.data());
                                else if (rc.tag == 16 && rc.kind == SpbNode::SET) parseRefSet(rc, vec);
                            }
                            if (!vec.empty()) gr.regRefs[rid] = std::move(vec);
                        }
                    }
                    if (hasGuid) roofGroups[guid16_to_key(itemGuid)] = std::move(gr);
                }
            }
        }
    }

    void loadAutogenDescriptions(const char* fsxRoot) {
        char path[512] = {};
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Autogen\\AutogenDescriptions.spb", fsxRoot);
        std::vector<SpbSymbol> syms;
        SpbNode root;
        if (!load_spb_file(path, syms, root)) return;

        for (const auto& s : root.children) {
            if (s.kind != SpbNode::SET) continue;
            if (s.tag == 7) {
                for (const auto& item : s.children) {
                    if (item.kind != SpbNode::SET) continue;
                    uint8_t itemGuid[16] = {};
                    bool hasGuid = false;
                    VegModelEntry vm;
                    for (const auto& ch : item.children) {
                        if (ch.tag == 4 && ch.kind == SpbNode::STR) hasGuid = parse_guid_str_le(ch.strVal.c_str(), itemGuid);
                        else if (ch.tag == 10 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 4) vm.minScale = read_f32_le(ch.bytes.data());
                        else if (ch.tag == 11 && ch.kind == SpbNode::FIXED && ch.bytes.size() == 4) vm.maxScale = read_f32_le(ch.bytes.data());
                        else if (ch.tag == 12 && ch.kind == SpbNode::SET) {
                            VegModelVariant vv;
                            for (const auto& mc : ch.children) {
                                if (mc.tag == 14 && mc.kind == SpbNode::FIXED && mc.bytes.size() == 4) vv.season = read_i32_le(mc.bytes.data());
                                else if (mc.tag == 13 && mc.kind == SpbNode::FIXED && mc.bytes.size() == 16) vv.mdlGuidKey = guid16_to_key(mc.bytes.data());
                            }
                            if (!vv.mdlGuidKey.empty()) vm.variants.push_back(std::move(vv));
                        }
                    }
                    if (hasGuid && !vm.variants.empty()) vegModels[guid16_to_key(itemGuid)] = std::move(vm);
                }
            } else if (s.tag == 16) {
                for (const auto& item : s.children) {
                    if (item.kind != SpbNode::SET) continue;
                    uint8_t itemGuid[16] = {};
                    bool hasGuid = false;
                    GroupingOrReg gr;
                    auto parseRefSet = [](const SpbNode& setNode, std::vector<WeightedRef>& outVec) {
                        WeightedRef wr;
                        for (const auto& rc : setNode.children) {
                            if (rc.tag == 19 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 16) wr.targetKey = guid16_to_key(rc.bytes.data());
                            else if (rc.tag == 20 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 4) wr.weight = read_f32_le(rc.bytes.data());
                        }
                        if (!wr.targetKey.empty()) outVec.push_back(std::move(wr));
                    };
                    for (const auto& ch : item.children) {
                        if (ch.tag == 4 && ch.kind == SpbNode::STR) hasGuid = parse_guid_str_le(ch.strVal.c_str(), itemGuid);
                        else if (ch.tag == 18 && ch.kind == SpbNode::SET) parseRefSet(ch, gr.directRefs);
                        else if (ch.tag == 22 && ch.kind == SpbNode::SET) {
                            gr.isReg = true;
                            int32_t rid = -1;
                            std::vector<WeightedRef> vec;
                            for (const auto& rc : ch.children) {
                                if (rc.tag == 23 && rc.kind == SpbNode::FIXED && rc.bytes.size() == 4) rid = read_i32_le(rc.bytes.data());
                                else if (rc.tag == 18 && rc.kind == SpbNode::SET) parseRefSet(rc, vec);
                            }
                            if (!vec.empty()) gr.regRefs[rid] = std::move(vec);
                        }
                    }
                    if (hasGuid) vegGroups[guid16_to_key(itemGuid)] = std::move(gr);
                }
            }
        }
    }

    void loadDefaultXml(const char* fsxRoot) {
        char path[512] = {};
        _snprintf_s(path, sizeof(path), _TRUNCATE, "%s\\Autogen\\default.xml", fsxRoot);
        FILE* fp = nullptr;
        if (fopen_s(&fp, path, "rb") != 0 || !fp) return;
        fseek(fp, 0, SEEK_END);
        long fsz = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        if (fsz <= 4 || fsz > 16 * 1024 * 1024) { fclose(fp); return; }
        std::vector<uint8_t> raw(static_cast<size_t>(fsz));
        if (fread(raw.data(), 1, raw.size(), fp) != raw.size()) { fclose(fp); return; }
        fclose(fp);

        std::string txt;
        if (raw.size() >= 2 && raw[0] == 0xff && raw[1] == 0xfe) {
            txt.reserve(raw.size() / 2);
            for (size_t i = 2; i + 1 < raw.size(); i += 2) {
                uint16_t ch = static_cast<uint16_t>(raw[i]) | (static_cast<uint16_t>(raw[i + 1]) << 8);
                txt.push_back((ch < 0x80) ? static_cast<char>(ch) : ' ');
            }
        } else {
            txt.assign(reinterpret_cast<const char*>(raw.data()), raw.size());
        }

        // Fast XML state scan for <REGION><CODE>..<CLASS><GUID>..<LIBRARYOBJECT><GUID>
        char curReg = 'K';
        bool inClass = false;
        bool inLibObj = false;
        std::string curClassGuid;
        std::vector<std::string> curObjs;

        auto extractTagVal = [&](size_t& p, const char* closeTag) -> std::string {
            size_t endp = txt.find(closeTag, p);
            if (endp == std::string::npos) return {};
            std::string v = txt.substr(p, endp - p);
            p = endp + strlen(closeTag);
            // trim whitespace & lowercase
            size_t a = 0; while (a < v.size() && (v[a] == ' ' || v[a] == '\t' || v[a] == '\r' || v[a] == '\n')) ++a;
            size_t b = v.size(); while (b > a && (v[b - 1] == ' ' || v[b - 1] == '\t' || v[b - 1] == '\r' || v[b - 1] == '\n')) --b;
            std::string out = v.substr(a, b - a);
            for (char& c : out) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
            return out;
        };

        auto flushClass = [&]() {
            if (!curClassGuid.empty() && !curObjs.empty()) {
                char keyBuf[64] = {};
                _snprintf_s(keyBuf, sizeof(keyBuf), _TRUNCATE, "%c:%s", curReg, curClassGuid.c_str());
                defXmlByRegAndClass[keyBuf] = curObjs;
                if (defXmlByClass.find(curClassGuid) == defXmlByClass.end()) {
                    defXmlByClass[curClassGuid] = curObjs;
                }
            }
            curClassGuid.clear();
            curObjs.clear();
        };

        size_t pos = 0;
        while (pos < txt.size()) {
            size_t lt = txt.find('<', pos);
            if (lt == std::string::npos) break;
            size_t gt = txt.find('>', lt + 1);
            if (gt == std::string::npos) break;
            std::string tag = txt.substr(lt + 1, gt - lt - 1);
            for (char& c : tag) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
            pos = gt + 1;

            if (tag == "code" && !inClass) {
                std::string code = extractTagVal(pos, "</code>");
                if (code.empty()) { size_t ep = txt.find("</CODE>", lt + 1); (void)ep; }
                if (!code.empty()) curReg = (code[0] >= 'a' && code[0] <= 'z') ? static_cast<char>(code[0] - 'a' + 'A') : code[0];
            } else if (tag == "class") {
                inClass = true; inLibObj = false; curClassGuid.clear(); curObjs.clear();
            } else if (tag == "/class") {
                flushClass(); inClass = false;
            } else if (tag == "libraryobject") {
                inLibObj = true;
            } else if (tag == "/libraryobject") {
                inLibObj = false;
            } else if (tag == "guid") {
                // find matching </guid> case-insensitively
                size_t endp = pos;
                while (endp + 7 <= txt.size()) {
                    if (txt[endp] == '<' && _strnicmp(&txt[endp], "</guid>", 7) == 0) break;
                    ++endp;
                }
                if (endp + 7 <= txt.size()) {
                    std::string gv = txt.substr(pos, endp - pos);
                    pos = endp + 7;
                    for (char& c : gv) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
                    if (inLibObj) {
                        uint8_t mg[16] = {};
                        if (parse_fs9_hex_to_guid16(gv.c_str(), mg)) {
                            curObjs.push_back(guid16_to_key(mg));
                        }
                    } else if (inClass && curClassGuid.empty()) {
                        curClassGuid = gv;
                    }
                }
            } else if (tag == "code") {
                size_t endp = pos;
                while (endp + 7 <= txt.size()) {
                    if (txt[endp] == '<' && _strnicmp(&txt[endp], "</code>", 7) == 0) break;
                    ++endp;
                }
                if (endp + 7 <= txt.size() && endp > pos) {
                    char ch = txt[pos];
                    if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
                    if (ch >= 'A' && ch <= 'Z') curReg = ch;
                    pos = endp + 7;
                }
            }
        }
    }

    std::string resolveMaterialTex(const std::string& matKey, int32_t regId) const {
        // Follow multi-hop MaterialSetRegional -> MaterialSet -> RegionalMaterial -> Material chains.
        std::string cur = matKey;
        for (int hop = 0; hop < 6 && !cur.empty(); ++hop) {
            auto itM = materials.find(cur);
            if (itM != materials.end() && !itM->second.texDay.empty()) {
                return itM->second.texDay;
            }
            auto itR = matRegs.find(cur);
            if (itR != matRegs.end() && !itR->second.empty()) {
                auto rIt = itR->second.find(regId);
                if (rIt == itR->second.end()) rIt = itR->second.find(-1);
                if (rIt == itR->second.end()) rIt = itR->second.begin();
                if (rIt->second == cur) break;
                cur = rIt->second;
                continue;
            }
            auto itD = matDirect.find(cur);
            if (itD != matDirect.end() && itD->second != cur) {
                cur = itD->second;
                continue;
            }
            break;
        }
        return std::string();
    }

    void collectVegModelsRec(const std::string& key, int32_t regId, int32_t season0to4,
                             float weightAccum, int depth, std::vector<VegResolvedChoice>& out) const {
        if (depth > 8 || out.size() >= 64) return;
        auto itM = vegModels.find(key);
        if (itM != vegModels.end()) {
            const auto& vm = itM->second;
            const VegModelVariant* pick = nullptr;
            for (const auto& v : vm.variants) {
                if (v.season == season0to4) { pick = &v; break; }
            }
            if (!pick) {
                for (const auto& v : vm.variants) {
                    if (v.season < 0) { pick = &v; break; }
                }
            }
            if (!pick && !vm.variants.empty()) pick = &vm.variants[0];
            if (pick && pick->mdlGuidKey.size() == 16) {
                VegResolvedChoice c = {};
                memcpy(c.mdlGuid, pick->mdlGuidKey.data(), 16);
                c.minScale = vm.minScale;
                c.maxScale = vm.maxScale;
                c.weight = (weightAccum > 0.0f) ? weightAccum : 1.0f;
                out.push_back(c);
            }
            return;
        }
        auto itG = vegGroups.find(key);
        if (itG == vegGroups.end()) return;
        const GroupingOrReg& gr = itG->second;
        const std::vector<WeightedRef>* refs = &gr.directRefs;
        if (gr.isReg) {
            auto rIt = gr.regRefs.find(regId);
            if (rIt == gr.regRefs.end()) rIt = gr.regRefs.find(-1);
            if (rIt == gr.regRefs.end() && !gr.regRefs.empty()) rIt = gr.regRefs.begin();
            if (rIt != gr.regRefs.end()) refs = &rIt->second;
        }
        float totalW = 0.0f;
        for (const auto& wr : *refs) totalW += (wr.weight > 0.0f) ? wr.weight : 1.0f;
        if (totalW <= 0.0f) totalW = 1.0f;
        for (const auto& wr : *refs) {
            float w = (wr.weight > 0.0f) ? wr.weight : 1.0f;
            collectVegModelsRec(wr.targetKey, regId, season0to4, weightAccum * (w / totalW), depth + 1, out);
        }
    }

    bool resolveRoof(const uint8_t reqGuid[16], int32_t regId, uint32_t seed,
                     uint8_t outMdlGuid[16], std::string& outRoofTex, float& outUOff, float& outVOff) const {
        static uint8_t kLegacyRoofsGuid[16] = {};
        static bool kLegacyInit = false;
        if (!kLegacyInit) {
            kLegacyInit = parse_guid_str_le("{c3cfa029-e92e-4865-9082-e5467811afe7}", kLegacyRoofsGuid);
        }
        std::string curKey = is_zero_guid(reqGuid) ? guid16_to_key(kLegacyRoofsGuid) : guid16_to_key(reqGuid);

        uint32_t rng = seed ^ 0x9e3779b9u;
        for (int depth = 0; depth < 8; ++depth) {
            auto itE = roofEntries.find(curKey);
            if (itE != roofEntries.end()) {
                memcpy(outMdlGuid, itE->second.mdlGuid, 16);
                outRoofTex = resolveMaterialTex(itE->second.matKey, regId);
                outUOff = itE->second.uOff;
                outVOff = itE->second.vOff;
                return true;
            }
            auto itG = roofGroups.find(curKey);
            if (itG == roofGroups.end()) return false;
            const GroupingOrReg& gr = itG->second;
            const std::vector<WeightedRef>* refs = &gr.directRefs;
            if (gr.isReg) {
                auto rIt = gr.regRefs.find(regId);
                if (rIt == gr.regRefs.end()) rIt = gr.regRefs.find(-1);
                if (rIt == gr.regRefs.end() && !gr.regRefs.empty()) rIt = gr.regRefs.begin();
                if (rIt != gr.regRefs.end()) refs = &rIt->second;
            }
            if (!refs || refs->empty()) return false;
            float totalW = 0.0f;
            for (const auto& wr : *refs) totalW += (wr.weight > 0.0f) ? wr.weight : 1.0f;
            rng = rng * 1664525u + 1013904223u;
            float targetW = (static_cast<float>((rng >> 8) & 0xffffu) / 65536.0f) * ((totalW > 0.0f) ? totalW : 1.0f);
            const WeightedRef* chosen = &(*refs)[0];
            float acc = 0.0f;
            for (const auto& wr : *refs) {
                acc += (wr.weight > 0.0f) ? wr.weight : 1.0f;
                if (acc >= targetW) { chosen = &wr; break; }
            }
            curKey = chosen->targetKey;
        }
        return false;
    }

    bool resolveAgn2Object(char regionChar, const uint8_t classGuid[16], uint32_t seed, uint8_t outMdlGuid[16]) const {
        if (is_zero_guid(classGuid)) return false;
        std::string clsHex = guid16_to_fs9_hex(classGuid);
        char regUp = (regionChar >= 'a' && regionChar <= 'z') ? static_cast<char>(regionChar - 'a' + 'A') : regionChar;
        char kbuf[64] = {};
        _snprintf_s(kbuf, sizeof(kbuf), _TRUNCATE, "%c:%s", regUp, clsHex.c_str());
        const std::vector<std::string>* vec = nullptr;
        auto it = defXmlByRegAndClass.find(kbuf);
        if (it != defXmlByRegAndClass.end()) vec = &it->second;
        else {
            _snprintf_s(kbuf, sizeof(kbuf), _TRUNCATE, "K:%s", clsHex.c_str());
            it = defXmlByRegAndClass.find(kbuf);
            if (it != defXmlByRegAndClass.end()) vec = &it->second;
            else {
                auto it2 = defXmlByClass.find(clsHex);
                if (it2 != defXmlByClass.end()) vec = &it2->second;
            }
        }
        if (!vec || vec->empty()) return false;
        const std::string& mkey = (*vec)[seed % vec->size()];
        if (mkey.size() != 16) return false;
        memcpy(outMdlGuid, mkey.data(), 16);
        return true;
    }
};

} // namespace fsx_agn
