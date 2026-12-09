// Clean-room implementation of simprop.dll (.spb 0xEBAC + XML property set parser)
#include <windows.h>
#include <objidl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr uint16_t kSpbMagic = 0xEBAC; // Observed as -0x1454 in SimPropertySet_ReadStream (0x20bbcc00)
LONG g_moduleInitCount = 0;

struct CleanPropertySet {
    LONG refCount = 1;
    std::map<std::string, std::string> props;

    void AddRef() { InterlockedIncrement(&refCount); }
    void Release() {
        if (InterlockedDecrement(&refCount) == 0) {
            delete this;
        }
    }
};

HRESULT parse_production_spb(const std::vector<uint8_t>& buf, CleanPropertySet* set) {
    // Production SimPropCompiler.exe .spb header:
    //   0x00: uint16 magic (0xEBAC)
    //   0x02: uint32 headerSize (0x10)
    //   0x0e: uint32 version (0x0300)
    //   0x12: uint32 symbolCount (1-based; symbolCount - 1 entries of 20 bytes at 0x2a)
    if (buf.size() < 0x2a) return E_FAIL;
    uint32_t symCount = 0;
    memcpy(&symCount, &buf[0x12], sizeof(symCount));
    if (symCount == 0 || symCount > 4096) return E_FAIL;

    const size_t tableEnd = 0x2a + static_cast<size_t>(symCount - 1) * 20;
    if (tableEnd + 8 > buf.size()) return E_FAIL;

    char countBuf[32];
    snprintf(countBuf, sizeof(countBuf), "%u", symCount - 1);
    set->props["#spb_symbol_count"] = countBuf;

    // Parse root node: [uint32 symId][uint32 blockSize]
    size_t pos = tableEnd;
    uint32_t rootSym = 0, rootSize = 0;
    memcpy(&rootSym, &buf[pos], 4);
    memcpy(&rootSize, &buf[pos + 4], 4);
    pos += 8;
    const size_t endPos = (pos + rootSize <= buf.size()) ? (pos + rootSize) : buf.size();

    while (pos + 4 <= endPos) {
        uint32_t symId = 0;
        memcpy(&symId, &buf[pos], 4);
        pos += 4;
        if (symId == 0) break; // End-of-children sentinel
        if (pos + 4 > endPos) break;

        uint32_t candidateLen = 0;
        memcpy(&candidateLen, &buf[pos], 4);

        char keyBuf[32];
        snprintf(keyBuf, sizeof(keyBuf), "sym:%u", symId);

        // Production .spb stores TEXT as [uint32 len][chars\0] (len >= 2 with printable first byte)
        // and fixed-size types (e.g. LONG2 version="1,0") inline as 8 bytes
        if (candidateLen >= 2 && pos + 4 + candidateLen <= endPos &&
            buf[pos + 4] >= 0x20 && buf[pos + 4] < 0x7f &&
            buf[pos + 4 + candidateLen - 1] == '\0') {
            pos += 4;
            const char* p = reinterpret_cast<const char*>(&buf[pos]);
            set->props[keyBuf] = std::string(p);
            pos += candidateLen;
        } else if (pos + 8 <= endPos) {
            // Fixed 8-byte scalar/pair (e.g. LONG2 version="1,0")
            int32_t v0 = 0, v1 = 0;
            memcpy(&v0, &buf[pos], 4);
            memcpy(&v1, &buf[pos + 4], 4);
            char valBuf[48];
            snprintf(valBuf, sizeof(valBuf), "%d,%d", v0, v1);
            set->props[keyBuf] = valBuf;
            pos += 8;
        } else {
            break;
        }
    }
    return S_OK;
}

HRESULT parse_spb_stream(IStream* stream, CleanPropertySet* set) {
    // Read remaining bytes from stream (after 2-byte magic 0xEBAC)
    std::vector<uint8_t> tail;
    uint8_t chunk[1024];
    ULONG n = 0;
    while (SUCCEEDED(stream->Read(chunk, sizeof(chunk), &n)) && n > 0) {
        tail.insert(tail.end(), chunk, chunk + n);
    }
    if (tail.size() < 4) return E_FAIL;

    // Distinguish production SimPropCompiler .spb (hdrSize == 0x10 and version 0x0300 at +0x0e)
    uint32_t firstDword = 0;
    memcpy(&firstDword, tail.data(), 4);
    if (firstDword == 0x10 && tail.size() >= 0x28) {
        uint32_t ver = 0;
        memcpy(&ver, &tail[0x0c], 4);
        if (ver == 0x0300) {
            std::vector<uint8_t> full(2 + tail.size());
            full[0] = 0xAC;
            full[1] = 0xEB;
            memcpy(&full[2], tail.data(), tail.size());
            return parse_production_spb(full, set);
        }
    }

    // Clean-room key-value .spb stream
    const uint32_t count = firstDword;
    if (count > 65536) return E_FAIL;
    size_t pos = 4;
    for (uint32_t i = 0; i < count; ++i) {
        if (pos + 2 > tail.size()) return E_FAIL;
        uint16_t klen = 0;
        memcpy(&klen, &tail[pos], 2);
        pos += 2;
        if (pos + klen + 2 > tail.size()) return E_FAIL;
        std::string key(reinterpret_cast<const char*>(&tail[pos]), klen);
        pos += klen;

        uint16_t vlen = 0;
        memcpy(&vlen, &tail[pos], 2);
        pos += 2;
        if (pos + vlen > tail.size()) return E_FAIL;
        std::string val(reinterpret_cast<const char*>(&tail[pos]), vlen);
        pos += vlen;

        set->props[key] = val;
    }
    return S_OK;
}

HRESULT parse_xml_buffer(const std::string& xml, CleanPropertySet* set) {
    size_t pos = 0;
    while (pos < xml.size()) {
        size_t open = xml.find('<', pos);
        if (open == std::string::npos) break;
        size_t close = xml.find('>', open + 1);
        if (close == std::string::npos) break;

        std::string tag = xml.substr(open + 1, close - open - 1);
        if (tag.empty() || tag[0] == '/' || tag[0] == '?' || tag[0] == '!') {
            pos = close + 1;
            continue;
        }
        // Strip attributes if present
        size_t space = tag.find_first_of(" \t\r\n");
        if (space != std::string::npos) tag.resize(space);
        if (!tag.empty() && tag.back() == '/') {
            pos = close + 1;
            continue;
        }

        std::string endTag = "</" + tag + ">";
        size_t endPos = xml.find(endTag, close + 1);
        if (endPos == std::string::npos) {
            pos = close + 1;
            continue;
        }

        std::string inner = xml.substr(close + 1, endPos - (close + 1));
        if (inner.find('<') == std::string::npos) {
            set->props[tag] = inner;
            pos = endPos + endTag.size();
        } else {
            // Container element (e.g. <SimBase.Document>): descend into children
            pos = close + 1;
        }
    }
    return S_OK;
}

HRESULT stream_from_file(const char* path, IStream** out_stream) {
    FILE* f = fopen(path, "rb");
    if (!f) return HRESULT_FROM_WIN32(ERROR_FILE_NOT_FOUND);
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len < 0) {
        fclose(f);
        return E_FAIL;
    }

    HGLOBAL hMem = GlobalAlloc(GMEM_MOVEABLE, static_cast<SIZE_T>(len > 0 ? len : 1));
    if (!hMem) {
        fclose(f);
        return E_OUTOFMEMORY;
    }
    void* ptr = GlobalLock(hMem);
    if (len > 0 && ptr) {
        fread(ptr, 1, static_cast<size_t>(len), f);
    }
    GlobalUnlock(hMem);
    fclose(f);

    HRESULT hr = CreateStreamOnHGlobal(hMem, TRUE, out_stream);
    if (FAILED(hr)) {
        GlobalFree(hMem);
    }
    return hr;
}

} // namespace

extern "C" {

int __cdecl SimProp_ModuleInit(HMODULE hMod) {
    (void)hMod;
    if (InterlockedIncrement(&g_moduleInitCount) == 1) {
        HRESULT hr = CoInitialize(nullptr);
        if (FAILED(hr) && hr != RPC_E_CHANGED_MODE) {
            InterlockedDecrement(&g_moduleInitCount);
            return static_cast<int>(hr);
        }
    }
    return S_OK;
}

int __cdecl SimPropertySet_CreateInstance(void** out_set) {
    if (!out_set) return E_POINTER;
    *out_set = new CleanPropertySet();
    return S_OK;
}

int __cdecl SimPropertySet_SetBool(void* set_ptr, const char* key, int val) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key) return E_INVALIDARG;
    set->props[key] = val ? "True" : "False";
    return S_OK;
}

int __cdecl SimPropertySet_GetBool(void* set_ptr, const char* key, int* out_val) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key || !out_val) return E_INVALIDARG;
    auto it = set->props.find(key);
    if (it == set->props.end()) return E_FAIL;
    *out_val = (_stricmp(it->second.c_str(), "True") == 0 || strcmp(it->second.c_str(), "1") == 0) ? 1 : 0;
    return S_OK;
}

int __cdecl SimPropertySet_SetLong(void* set_ptr, const char* key, int32_t val) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key) return E_INVALIDARG;
    char buf[32];
    snprintf(buf, sizeof(buf), "%ld", static_cast<long>(val));
    set->props[key] = buf;
    return S_OK;
}

int __cdecl SimPropertySet_GetLong(void* set_ptr, const char* key, int32_t* out_val) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key || !out_val) return E_INVALIDARG;
    auto it = set->props.find(key);
    if (it == set->props.end()) return E_FAIL;
    *out_val = static_cast<int32_t>(strtol(it->second.c_str(), nullptr, 0));
    return S_OK;
}

int __cdecl SimPropertySet_SetText(void* set_ptr, const char* key, const char* val) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key || !val) return E_INVALIDARG;
    set->props[key] = val;
    return S_OK;
}

int __cdecl SimPropertySet_GetText(void* set_ptr, const char* key, char* out_buf, uint32_t buf_len) {
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !key || !out_buf || buf_len == 0) return E_INVALIDARG;
    auto it = set->props.find(key);
    if (it == set->props.end()) return E_FAIL;
    snprintf(out_buf, buf_len, "%s", it->second.c_str());
    return S_OK;
}

int __cdecl SimPropertySet_ReadXMLStream(IStream* stream, void* schema, void* err_cb, uint32_t flags, void** out_set) {
    (void)schema; (void)err_cb; (void)flags;
    if (!stream || !out_set) return E_INVALIDARG;
    *out_set = nullptr;

    std::string xml;
    char chunk[1024];
    ULONG n = 0;
    while (SUCCEEDED(stream->Read(chunk, sizeof(chunk), &n)) && n > 0) {
        xml.append(chunk, n);
    }

    auto* set = new CleanPropertySet();
    HRESULT hr = parse_xml_buffer(xml, set);
    if (FAILED(hr)) {
        set->Release();
        return static_cast<int>(hr);
    }
    *out_set = set;
    return S_OK;
}

int __cdecl SimPropertySet_ReadXMLFile(const char* path, void* schema, void* err_cb, uint32_t flags, void** out_set) {
    if (!path || !out_set) return E_INVALIDARG;
    IStream* stream = nullptr;
    HRESULT hr = stream_from_file(path, &stream);
    if (FAILED(hr)) return static_cast<int>(hr);
    int rc = SimPropertySet_ReadXMLStream(stream, schema, err_cb, flags, out_set);
    stream->Release();
    return rc;
}

int __cdecl SimPropertySet_ReadStream(IStream* stream, void* schema, void* err_cb, uint8_t flags, int reserved, uint32_t extra_flags, void** out_set) {
    (void)reserved;
    if (!stream || !out_set) return E_INVALIDARG;
    *out_set = nullptr;

    uint16_t magic = 0;
    ULONG readBytes = 0;
    HRESULT hr = stream->Read(&magic, sizeof(magic), &readBytes);
    if (FAILED(hr) || readBytes != sizeof(magic)) return E_FAIL;

    if (magic == kSpbMagic && (flags & 2) == 0) {
        auto* set = new CleanPropertySet();
        hr = parse_spb_stream(stream, set);
        if (FAILED(hr)) {
            set->Release();
            return static_cast<int>(hr);
        }
        *out_set = set;
        return S_OK;
    }

    if ((flags & 1) == 0) {
        LARGE_INTEGER rewind = {};
        rewind.QuadPart = -2;
        hr = stream->Seek(rewind, STREAM_SEEK_CUR, nullptr);
        if (FAILED(hr)) return static_cast<int>(hr);
        return SimPropertySet_ReadXMLStream(stream, schema, err_cb, extra_flags, out_set);
    }

    return E_FAIL;
}

int __cdecl SimPropertySet_ReadFile(const char* path, void* schema, void* err_cb, uint32_t flags, int reserved, uint32_t extra_flags, void** out_set) {
    if (!path || !out_set) return E_INVALIDARG;
    if (flags & 2) {
        return SimPropertySet_ReadXMLFile(path, schema, err_cb, extra_flags, out_set);
    }
    IStream* stream = nullptr;
    HRESULT hr = stream_from_file(path, &stream);
    if (FAILED(hr)) return static_cast<int>(hr);
    int rc = SimPropertySet_ReadStream(stream, schema, err_cb, static_cast<uint8_t>(flags), reserved, extra_flags, out_set);
    stream->Release();
    return rc;
}

int __cdecl SimPropertySet_WriteFile(void* set_ptr, const char* path, uint32_t flags, void* err_cb) {
    (void)err_cb;
    auto* set = static_cast<CleanPropertySet*>(set_ptr);
    if (!set || !path || !*path) return E_INVALIDARG;

    FILE* f = fopen(path, "wb");
    if (!f) return HRESULT_FROM_WIN32(ERROR_CANNOT_MAKE);

    if (flags & 0x200) {
        // Binary .spb format (0xEBAC magic)
        const uint16_t magic = kSpbMagic;
        const uint32_t count = static_cast<uint32_t>(set->props.size());
        fwrite(&magic, sizeof(magic), 1, f);
        fwrite(&count, sizeof(count), 1, f);
        for (const auto& kv : set->props) {
            const uint16_t klen = static_cast<uint16_t>(kv.first.size());
            const uint16_t vlen = static_cast<uint16_t>(kv.second.size());
            fwrite(&klen, sizeof(klen), 1, f);
            if (klen > 0) fwrite(kv.first.data(), 1, klen, f);
            fwrite(&vlen, sizeof(vlen), 1, f);
            if (vlen > 0) fwrite(kv.second.data(), 1, vlen, f);
        }
    } else {
        fprintf(f, "<SimBase.Document>\n");
        for (const auto& kv : set->props) {
            fprintf(f, "  <%s>%s</%s>\n", kv.first.c_str(), kv.second.c_str(), kv.first.c_str());
        }
        fprintf(f, "</SimBase.Document>\n");
    }

    fclose(f);
    return S_OK;
}

} // extern "C"
