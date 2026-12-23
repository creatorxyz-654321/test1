// =============================================================================
//  fx_blood.h  --  09B8 (script blood gush) near the player, without the jitter.
//
//  Same cause as the other script effects: the coordinates are worked out before the player is moved. A call made by a
//  script near the player is held and made after the world has moved, at the same offset from him.
//  Own switch, radius and queue. Shared with fx_world.h: the two hook points (script processing, g_fx.Update).
//
//  Fx_c::AddBlood may create its drops through FxSystem_c::AddParticle, which fx_world.h watches for 095C. While this file
//  calls AddBlood during scripts that watch is switched off, so this switch alone decides what happens to blood.
// =============================================================================
#pragma once
#include "fx_world.h"

namespace fxblood {

typedef void (__thiscall *BloodFn)(void*, const float*, const float*, unsigned, unsigned);
static BloodFn blood = reinterpret_cast<BloodFn>((uintptr_t)0x49EB00);     // Fx_c::AddBlood (GTA SA 1.0 US)

struct Held { void* self; fxw::Call at; float dir[3]; unsigned amount, light; };
static const int kMax = 128;
static Held     queue[kMax];
static int      count = 0;
static bool     enabled = true;
static float    radius = 6.0f;
static unsigned moved = 0;          // for the log

static void __fastcall Thunk(void* self, void*, const float* pos, const float* dir, unsigned amount, unsigned light) {
    const fxb::Mat* m = fxw::inScripts && enabled && fxw::getPlayer && pos && dir && count < kMax ? fxw::getPlayer() : nullptr;
    if (m) {
        const float dx = pos[0] - m->p[0], dy = pos[1] - m->p[1], dz = pos[2] - m->p[2];
        if (dx * dx + dy * dy + dz * dz <= radius * radius) {
            Held& h = queue[count++];
            h.self = self; h.amount = amount; h.light = light; h.at.player = *m;
            memcpy(h.at.pos, pos, sizeof(h.at.pos));
            memcpy(h.dir, dir, sizeof(h.dir));
            ++moved;
            return;
        }
    }
    const bool was = fxw::inScripts;
    fxw::inScripts = false;
    blood(self, pos, dir, amount, light);
    fxw::inScripts = was;
}

static inline void flush() {
    const fxb::Mat* now = count && fxw::getPlayer ? fxw::getPlayer() : nullptr;
    const int n = count;
    count = 0;
    for (int i = 0; i < n; ++i) {
        const Held& h = queue[i];
        float p[3];
        if (now) fxw::follow(h.at, *now, p); else memcpy(p, h.at.pos, sizeof(p));
        blood(h.self, p, h.dir, h.amount, h.light);
    }
}

} // namespace fxblood
