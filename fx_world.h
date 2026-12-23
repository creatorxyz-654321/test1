// =============================================================================
//  fx_world.h  --  script effects at world coordinates near the player: 09E5 light, 016F shadow, 095C smoke, 08EB sparks.
//
//  A script works out the coordinates from the player BEFORE CWorld::Process moves him, and these opcodes create the effect
//  at once, so it is drawn where he was: it trails by one frame of movement, which varies with frame time = jitter.
//
//  Fix: while CTheScripts::Process runs, a call that is near the player is held back. After the world has moved (right
//  before g_fx.Update) it is made with the same offset from the player, at his new position and heading.
//  Calls made by the game itself, and script effects further away, go straight through.
// =============================================================================
#pragma once
#include <cstdint>
#include <cstring>
#include "fx_bone.h"          // Mat, toLocal, fromLocal (maths only, no shared state)

namespace fxw {

enum Kind { LIGHT, SHADOW, SPARKS, SMOKE, KINDS };

struct Call {
    int      kind;
    void*    self;                  // this pointer (sparks, smoke)
    unsigned a[14];                 // the stack arguments
    float    pos[3], vec[3], mult[7];       // copies of what the arguments point at
    fxb::Mat player;                // the player when the script made the call
};

static const int   kMaxCalls = 512;
static const float kMaxShift = 30.0f;          // more than this in one frame is a teleport

static Call     queue[kMaxCalls];
static int      count = 0;
static bool     inScripts = false;
static bool     enabled = true;
static float    radius = 6.0f;
static unsigned held[KINDS] = {};              // for the log
static const fxb::Mat* (*getPlayer)() = nullptr;

// The original game functions (GTA SA 1.0 US).
typedef void (__cdecl    *LightFn)(unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned);
typedef void (__cdecl    *ShadowFn)(unsigned, const float*, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned);
typedef void (__thiscall *SparksFn)(void*, const float*, const float*, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned);
typedef void (__thiscall *SmokeFn)(void*, const float*, const float*, unsigned, const float*, unsigned, unsigned, unsigned, unsigned);
static LightFn  light  = reinterpret_cast<LightFn>((uintptr_t)0x7000E0);     // CPointLights::AddLight
static ShadowFn shadow = reinterpret_cast<ShadowFn>((uintptr_t)0x707930);    // CShadows::StoreShadowToBeRendered
static SparksFn sparks = reinterpret_cast<SparksFn>((uintptr_t)0x49F040);    // Fx_c::AddSparks
static SmokeFn  smoke  = reinterpret_cast<SmokeFn>((uintptr_t)0x4AA440);     // FxSystem_c::AddParticle

// A queue slot if this call is to be held back, else null.
static inline Call* hold(Kind kind, const float* pos) {
    if (!inScripts || !enabled || !getPlayer || !pos || count >= kMaxCalls) return nullptr;
    const fxb::Mat* m = getPlayer();
    if (!m) return nullptr;
    const float dx = pos[0] - m->p[0], dy = pos[1] - m->p[1], dz = pos[2] - m->p[2];
    if (!(dx * dx + dy * dy + dz * dz <= radius * radius)) return nullptr;
    Call& c = queue[count++];
    c.kind = kind; c.self = nullptr; c.player = *m;
    memcpy(c.pos, pos, sizeof(c.pos));
    held[kind]++;
    return &c;
}

// The same offset from the player as when the script asked, around where he is now.
static inline void follow(const Call& c, const fxb::Mat& now, float* p) {
    const float d[3] = { c.pos[0] - c.player.p[0], c.pos[1] - c.player.p[1], c.pos[2] - c.player.p[2] };
    float l[3], w[3];
    fxb::toLocal(c.player, d, l);
    fxb::fromLocal(now, l, w);
    const float mx = now.p[0] - c.player.p[0], my = now.p[1] - c.player.p[1], mz = now.p[2] - c.player.p[2];
    const bool teleport = !(mx * mx + my * my + mz * mz <= kMaxShift * kMaxShift);
    for (int i = 0; i < 3; ++i) p[i] = teleport ? c.pos[i] : now.p[i] + w[i];
}

static void __cdecl LightThunk(unsigned type, unsigned x, unsigned y, unsigned z, unsigned dx, unsigned dy, unsigned dz,
                               unsigned rad, unsigned r, unsigned g, unsigned b, unsigned fog, unsigned extra, unsigned ent) {
    const unsigned a[14] = { type, x, y, z, dx, dy, dz, rad, r, g, b, fog, extra, ent };
    float pos[3]; memcpy(pos, a + 1, sizeof(pos));
    // A light tied to an entity is left alone: its pointer may not outlive the frame.
    if (!ent) if (Call* c = hold(LIGHT, pos)) { memcpy(c->a, a, sizeof(a)); return; }
    light(type, x, y, z, dx, dy, dz, rad, r, g, b, fog, extra, ent);
}

static void __cdecl ShadowThunk(unsigned type, const float* pos, unsigned fx, unsigned fy, unsigned sx, unsigned sy,
                                unsigned inten, unsigned r, unsigned g, unsigned b) {
    if (Call* c = hold(SHADOW, pos)) {
        const unsigned a[10] = { type, 0, fx, fy, sx, sy, inten, r, g, b };
        memcpy(c->a, a, sizeof(a)); return;
    }
    shadow(type, pos, fx, fy, sx, sy, inten, r, g, b);
}

// thiscall written as fastcall with an unused edx: ecx = this, the callee removes the stack arguments.
static void __fastcall SparksThunk(void* self, void*, const float* origin, const float* dir, unsigned force, unsigned amount,
                                   unsigned ax, unsigned ay, unsigned az, unsigned type, unsigned spread, unsigned life) {
    if (dir) if (Call* c = hold(SPARKS, origin)) {
        const unsigned a[10] = { 0, 0, force, amount, ax, ay, az, type, spread, life };
        memcpy(c->a, a, sizeof(a)); memcpy(c->vec, dir, sizeof(c->vec)); c->self = self; return;
    }
    sparks(self, origin, dir, force, amount, ax, ay, az, type, spread, life);
}

static void __fastcall SmokeThunk(void* self, void*, const float* pos, const float* vel, unsigned time, const float* mult,
                                  unsigned rot, unsigned lit, unsigned limit, unsigned local) {
    if (vel && mult && !(local & 0xFF)) if (Call* c = hold(SMOKE, pos)) {
        const unsigned a[8] = { 0, 0, time, 0, rot, lit, limit, local };
        memcpy(c->a, a, sizeof(a)); memcpy(c->vec, vel, sizeof(c->vec)); memcpy(c->mult, mult, sizeof(c->mult)); c->self = self; return;
    }
    smoke(self, pos, vel, time, mult, rot, lit, limit, local);
}

// After the world has moved: make the held calls.
static inline void flush() {
    const fxb::Mat* now = count && getPlayer ? getPlayer() : nullptr;
    const int n = count;
    count = 0;
    for (int i = 0; i < n; ++i) {
        const Call& c = queue[i];
        float p[3];
        if (now) follow(c, *now, p); else memcpy(p, c.pos, sizeof(p));
        const unsigned* a = c.a;
        if (c.kind == LIGHT) {
            unsigned q[3]; memcpy(q, p, sizeof(q));
            light(a[0], q[0], q[1], q[2], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13]);
        }
        else if (c.kind == SHADOW) shadow(a[0], p, a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9]);
        else if (c.kind == SPARKS) sparks(c.self, p, c.vec, a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9]);
        else                       smoke(c.self, p, c.vec, a[2], c.mult, a[4], a[5], a[6], a[7]);
    }
}

} // namespace fxw
