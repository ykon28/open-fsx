// Clean-room visualfx.dll: CPU particle system (exhaust/smoke, dust, contrails, spray).
#include <math.h>
#include <stdint.h>
#include <vector>

struct VFXState {
    double x, y, z;
    double size;
    double alpha;
    int    type;
    float  r, g, b;
};

namespace {

enum VfxType { VFX_SMOKE = 0, VFX_DUST = 1, VFX_CONTRAIL = 2, VFX_SPRAY = 3 };

struct Particle {
    double   x, y, z;
    double   vx, vy, vz;
    double   life, maxLife;
    double   size0, size1;
    int      type;
    float    r, g, b;
};

std::vector<Particle> g_particles;
int g_maxParticles = 4096;

void applyType(const Particle& p, double& buoy, double& drag, float& r, float& g, float& b) {
    switch (p.type) {
    case VFX_SMOKE:    buoy = 0.45; drag = 0.8; r = 0.54f; g = 0.54f; b = 0.57f; break;
    case VFX_DUST:     buoy = 0.40; drag = 2.2; r = 0.74f; g = 0.64f; b = 0.45f; break;
    case VFX_CONTRAIL: buoy = 0.00; drag = 4.0; r = 0.92f; g = 0.94f; b = 0.98f; break;
    case VFX_SPRAY:    buoy = 0.90; drag = 2.8; r = 0.86f; g = 0.92f; b = 0.96f; break;
    default:           buoy = 0.00; drag = 1.0; r = 1.00f; g = 1.00f; b = 1.00f; break;
    }
}

} // namespace

extern "C" {

// Ordinal 1
int __cdecl VFX_Init(int maxParticles) {
    g_particles.clear();
    g_maxParticles = (maxParticles > 0 && maxParticles <= 65536) ? maxParticles : 4096;
    g_particles.reserve(static_cast<size_t>(g_maxParticles));
    return 0;
}

// Ordinal 2
void __cdecl VFX_Deinit(void) {
    g_particles.clear();
}

// Ordinal 3
int __cdecl VFX_Spawn(int type, double x, double y, double z,
                      double vx, double vy, double vz,
                      double life, double size0, double size1) {
    if (static_cast<int>(g_particles.size()) >= g_maxParticles) return -1;
    if (!(life > 0.0)) return -1;
    Particle p = {};
    p.x = x; p.y = y; p.z = z;
    p.vx = vx; p.vy = vy; p.vz = vz;
    p.life = life;
    p.maxLife = life;
    p.size0 = (size0 > 0.01) ? size0 : 0.01;
    p.size1 = (size1 > p.size0) ? size1 : p.size0;
    p.type = type;
    double buoy, drag;
    applyType(p, buoy, drag, p.r, p.g, p.b);
    g_particles.push_back(p);
    return static_cast<int>(g_particles.size()) - 1;
}

// Ordinal 4: deterministic LCG burst emission
int __cdecl VFX_Emit(int type, double x, double y, double z,
                     double vx, double vy, double vz,
                     int count, double spread, double life, double size0, double size1) {
    static uint32_t seed = 0x1234567u;
    if (count <= 0) return 0;
    int made = 0;
    for (int i = 0; i < count; ++i) {
        seed = seed * 1664525u + 1013904223u;
        const double u1 = ((seed >> 8) & 0xffff) / 65535.0 - 0.5;
        seed = seed * 1664525u + 1013904223u;
        const double u2 = ((seed >> 8) & 0xffff) / 65535.0 - 0.5;
        seed = seed * 1664525u + 1013904223u;
        const double u3 = ((seed >> 8) & 0xffff) / 65535.0 - 0.5;
        const int r = VFX_Spawn(type,
                                x + u1 * spread, y + u2 * spread * 0.5, z + u3 * spread,
                                vx + u1 * 2.0, vy + u2 * 1.0, vz + u3 * 2.0,
                                life * (0.75 + 0.5 * fabs(u1)),
                                size0, size1);
        if (r >= 0) ++made;
    }
    return made;
}

// Ordinal 5
int __cdecl VFX_Tick(double dt) {
    if (!(dt > 0.0)) return -1;
    if (dt > 0.5) dt = 0.5;
    for (size_t i = 0; i < g_particles.size();) {
        Particle& p = g_particles[i];
        double buoy, drag;
        float cr, cg, cb;
        applyType(p, buoy, drag, cr, cg, cb);
        p.vy += buoy * dt;
        const double damp = (drag > 0.0) ? exp(-drag * dt) : 1.0;
        p.vx *= damp; p.vy *= damp; p.vz *= damp;
        p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
        p.life -= dt;
        if (p.life <= 0.0) {
            g_particles.erase(g_particles.begin() + static_cast<std::ptrdiff_t>(i));
            continue;
        }
        ++i;
    }
    return static_cast<int>(g_particles.size());
}

// Ordinal 6
int __cdecl VFX_Count(void) { return static_cast<int>(g_particles.size()); }

// Ordinal 7
int __cdecl VFX_Get(int index, VFXState* out) {
    if (!out || index < 0 || static_cast<size_t>(index) >= g_particles.size()) return -1;
    const Particle& p = g_particles[static_cast<size_t>(index)];
    const double t = 1.0 - (p.life / p.maxLife);
    out->x = p.x; out->y = p.y; out->z = p.z;
    out->size = p.size0 + (p.size1 - p.size0) * t;
    const double fadeIn = (t < 0.12) ? (t / 0.12) : 1.0;
    out->alpha = fadeIn * (1.0 - t) * 0.62;
    out->type = p.type;
    out->r = p.r; out->g = p.g; out->b = p.b;
    return 0;
}

} // extern "C"
