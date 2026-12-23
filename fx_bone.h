// =============================================================================
//  fx_bone.h  --  particles attached to the PLAYER's bones (0883) without the jitter.     [SDK-free, unit-tested offline]
//
//  0883 makes the particle system point at a matrix of the player's skeleton. CGame::Process moves the player first
//  (CWorld::Process), then creates particles (g_fx.Update), and the skeleton is only rebuilt later, when the ped is drawn.
//  So particles are born where the bone was LAST frame: they trail the hand by one frame of movement, and because the
//  frame time varies, that distance varies too = jitter.
//
//  Fix: after each drawn frame remember every bone's pose RELATIVE to the player. During g_fx.Update only, point the
//  affected systems at (that relative pose) x (the player's matrix of NOW), then give them their own pointer back.
//  Nothing else is written: no entity, no skeleton, and no system that is not on a player bone.
// =============================================================================
#pragma once
#include <cmath>
#include <cstddef>
#include <cstring>

namespace fxb {

// RwMatrix / the first 64 bytes of CMatrix.
struct Mat { float r[3]; unsigned flags; float u[3]; unsigned pad1; float a[3]; unsigned pad2; float p[3]; unsigned pad3; };

// The part of FxSystem_c that is read here. link0 / link1 are the list's next / previous pointers.
struct Sys { void* link0; void* link1; void* blueprint; Mat* parent; Mat local; unsigned char other[0x12]; unsigned char sysFlags; };
static_assert(sizeof(void*) != 4 || (offsetof(Sys, parent) == 0x0C && offsetof(Sys, sysFlags) == 0x62), "FxSystem_c layout");
// TList_c<FxSystem_c> (g_fxMan + 0xC): two end pointers and a count.
struct List { void* end0; void* end1; unsigned count; };

static const int   kMaxNodes   = 64;
static const int   kMaxSystems = 1024;
static const int   kMaxSwapped = 64;
static const float kMaxLocal   = 3.0f;          // a bone further than this from the player is not a believable pose

// Coordinates of world vector v in the frame m (m is a ped matrix: orthonormal).
static inline void toLocal(const Mat& m, const float* v, float* out) {
    const float x = v[0] * m.r[0] + v[1] * m.r[1] + v[2] * m.r[2];
    const float y = v[0] * m.u[0] + v[1] * m.u[1] + v[2] * m.u[2];
    const float z = v[0] * m.a[0] + v[1] * m.a[1] + v[2] * m.a[2];
    out[0] = x; out[1] = y; out[2] = z;
}
static inline void fromLocal(const Mat& m, const float* c, float* out) {
    const float x = m.r[0] * c[0] + m.u[0] * c[1] + m.a[0] * c[2];
    const float y = m.r[1] * c[0] + m.u[1] * c[1] + m.a[1] * c[2];
    const float z = m.r[2] * c[0] + m.u[2] * c[1] + m.a[2] * c[2];
    out[0] = x; out[1] = y; out[2] = z;
}

class BoneFix {
    const Mat* bones = nullptr;                 // the skeleton the record belongs to
    int   num = 0;
    bool  ok[kMaxNodes] = {};
    Mat   local[kMaxNodes];                     // bone pose relative to the player, from the last drawn frame
    Mat   seen[kMaxNodes];                      // world matrices as last read, to notice a skeleton that was not rebuilt
    Mat   seenPlayer;
    alignas(16) Mat out[kMaxNodes];
    Sys*  swapped[kMaxSwapped];
    int   swappedNode[kMaxSwapped];
    int   nSwapped = 0;

    // Every system in the list. Follows both links from both ends, so it does not matter which one is "next".
    static int collect(const List& list, Sys** all) {
        int n = 0;
        auto push = [&](void* p) {
            if (!p || n >= kMaxSystems) return;
            for (int i = 0; i < n; ++i) if (all[i] == p) return;
            all[n++] = static_cast<Sys*>(p);
        };
        if (!list.count) return 0;
        push(list.end0); push(list.end1);
        for (int i = 0; i < n; ++i) { push(all[i]->link0); push(all[i]->link1); }
        return n;
    }

public:
    void reset() { bones = nullptr; num = 0; nSwapped = 0; memset(ok, 0, sizeof(ok)); }

    // After the frame was drawn.
    void record(const Mat& player, const Mat* skeleton, int nodes) {
        if (!skeleton || nodes < 1 || nodes > kMaxNodes) { reset(); return; }
        if (skeleton != bones || nodes != num) { reset(); bones = skeleton; num = nodes; }
        else if (!memcmp(seen, skeleton, sizeof(Mat) * num) && memcmp(&seenPlayer, &player, sizeof(Mat)))
            return;                             // player moved but the skeleton did not (not drawn): keep the old record
        memcpy(seen, skeleton, sizeof(Mat) * num);
        seenPlayer = player;
        for (int i = 0; i < num; ++i) {
            const Mat& b = skeleton[i];
            const float d[3] = { b.p[0] - player.p[0], b.p[1] - player.p[1], b.p[2] - player.p[2] };
            Mat l = b;
            toLocal(player, b.r, l.r); toLocal(player, b.u, l.u); toLocal(player, b.a, l.a); toLocal(player, d, l.p);
            const float len2 = l.p[0] * l.p[0] + l.p[1] * l.p[1] + l.p[2] * l.p[2];
            ok[i] = len2 < kMaxLocal * kMaxLocal;           // false for NaN too
            if (ok[i]) local[i] = l;
        }
    }

    // Right before g_fx.Update. Returns how many systems were redirected.
    int begin(const List& list, const Mat& player, const Mat* skeleton, int nodes) {
        nSwapped = 0;
        if (!bones || skeleton != bones || nodes != num) return 0;
        Sys* all[kMaxSystems];
        const int n = collect(list, all);
        for (int k = 0; k < n && nSwapped < kMaxSwapped; ++k) {
            Sys* s = all[k];
            if (s->sysFlags & 1) continue;                  // owns a private copy of a matrix: not attached to a bone
            int node = -1;
            for (int i = 0; i < num; ++i) if (s->parent == bones + i) { node = i; break; }
            if (node < 0 || !ok[node]) continue;            // not on a player bone: untouched
            const Mat& l = local[node];
            Mat w = l;
            fromLocal(player, l.r, w.r); fromLocal(player, l.u, w.u); fromLocal(player, l.a, w.a); fromLocal(player, l.p, w.p);
            for (int c = 0; c < 3; ++c) w.p[c] += player.p[c];
            out[node] = w;
            s->parent = &out[node];
            swapped[nSwapped] = s; swappedNode[nSwapped] = node; ++nSwapped;
        }
        return nSwapped;
    }

    // Right after g_fx.Update. The update destroys finished systems, so only those still listed are written.
    void end(const List& list) {
        if (!nSwapped) return;
        Sys* all[kMaxSystems];
        const int n = collect(list, all);
        for (int i = 0; i < nSwapped; ++i)
            for (int k = 0; k < n; ++k)
                if (all[k] == swapped[i] && all[k]->parent == &out[swappedNode[i]]) {
                    all[k]->parent = const_cast<Mat*>(bones + swappedNode[i]);
                    break;
                }
        nSwapped = 0;
    }
};

} // namespace fxb
