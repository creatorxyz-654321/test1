// =============================================================================
//  mm_follow.h  --  AttachSync v35: follow Motion Matching's skeleton changes.     [SDK-free, unit-tested offline]
//
//  Motion Matching never writes CPed::m_matrix. Its whole-body yaw / lean / foot-IK pelvis move all happen on the skeleton
//  matrices inside its ped-render hook. Anything AttachSync keeps next to the player (held rig, grabbed ped, grabbed vehicle)
//  is placed from the entity matrix / hold task, so it never sees that motion.
//
//  MM exports, for every skeleton node, the world matrix BEFORE its chain (pre) and AFTER it (post). For one bone,
//      world transform W :  p' = post.p + R_post * R_pre^-1 * (p - pre.p)
//  is exactly "what Motion Matching did to this bone". It is a rigid transform, so the same W moves everything that is
//  rigidly attached to the bone. For a world rotation about any pivot the result equals that rotation exactly.
//
//  Which space the ENGINE placed an entity in (raw bone, or last frame's modified bone) is not known in advance, so it is
//  measured: the entity's pose in the bone's frame is constant in the space the engine used (see Space / Decide).
// =============================================================================
#pragma once
#include <cmath>
#include <cstring>

namespace mmf {

struct V3 { float x, y, z; };
static inline V3 v3(float x, float y, float z) { V3 v; v.x = x; v.y = y; v.z = z; return v; }
static inline V3 add(const V3& a, const V3& b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 sub(const V3& a, const V3& b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 mul(const V3& a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float mag(const V3& a) { return sqrtf(dot(a, a)); }
static inline V3 cross(const V3& a, const V3& b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline V3 norm(const V3& a) { const float m = mag(a); return m > 1e-6f ? mul(a, 1.0f / m) : a; }

// Orthonormal frame (rows of an RwMatrix: right, up, at) plus origin.
struct Frame { V3 r, u, a, p; };

static inline V3 toLocal(const Frame& o, const V3& v) { return v3(dot(v, o.r), dot(v, o.u), dot(v, o.a)); }
static inline V3 fromLocal(const Frame& n, const V3& c) {
    return v3(n.r.x * c.x + n.u.x * c.y + n.a.x * c.z,
              n.r.y * c.x + n.u.y * c.y + n.a.y * c.z,
              n.r.z * c.x + n.u.z * c.y + n.a.z * c.z);
}
static inline V3 rebaseVec(const V3& v, const Frame& o, const Frame& n) { return fromLocal(n, toLocal(o, v)); }
static inline V3 rebasePoint(const V3& p, const Frame& o, const Frame& n) { return add(n.p, rebaseVec(sub(p, o.p), o, n)); }
static inline Frame rebaseFrame(const Frame& f, const Frame& o, const Frame& n) {
    Frame r;
    r.r = rebaseVec(f.r, o, n); r.u = rebaseVec(f.u, o, n); r.a = rebaseVec(f.a, o, n);
    r.p = rebasePoint(f.p, o, n);
    return r;
}

// v36: world yaw about a vertical axis through `pivot` (degrees, counter-clockwise seen from above, +Z up) as a frame pair for rebaseFrame():
// rebaseFrame(f, yawIdentity(c), yawFrame(c, deg)) rotates f by deg about the vertical line through c. Used for the yaw a playing turn clip
// puts on the skeleton: it is part of the pose Motion Matching receives, so pre -> post does not contain it.
static inline Frame yawIdentity(const V3& pivot) { Frame f; f.r = v3(1, 0, 0); f.u = v3(0, 1, 0); f.a = v3(0, 0, 1); f.p = pivot; return f; }
static inline Frame yawFrame(const V3& pivot, float deg) {
    const float c = cosf(deg * 0.017453292f), s = sinf(deg * 0.017453292f);
    Frame f; f.r = v3(c, s, 0); f.u = v3(-s, c, 0); f.a = v3(0, 0, 1); f.p = pivot; return f;
}

// 16 floats = RwMatrix (right+flags, up+flags, at+flags, pos+pad). Orthonormalised, so a scaled bone matrix cannot skew the maths.
static inline bool frameFromMatrix(const float* m, Frame& out) {
    V3 r = v3(m[0], m[1], m[2]), u = v3(m[4], m[5], m[6]);
    if (mag(r) < 1e-4f || mag(u) < 1e-4f) return false;
    r = norm(r);
    u = sub(u, mul(r, dot(u, r)));
    if (mag(u) < 1e-4f) return false;
    u = norm(u);
    out.r = r; out.u = u; out.a = cross(r, u);
    out.p = v3(m[12], m[13], m[14]);
    for (int i = 0; i < 16; ++i) if (!(fabsf(m[i]) < 1e9f)) return false;     // NaN / inf / garbage
    return true;
}

// Rotation angle (degrees) between two frames.
static inline float angleDeg(const Frame& o, const Frame& n) {
    float c = (dot(o.r, n.r) + dot(o.u, n.u) + dot(o.a, n.a) - 1.0f) * 0.5f;
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * 57.29577951f;
}
static inline float shift(const Frame& o, const Frame& n) { return mag(sub(n.p, o.p)); }

// Pose of an entity expressed in a bone's frame.
struct Pose { bool valid; V3 pos, r, u, a; };
static inline Pose emptyPose() { Pose p; memset(&p, 0, sizeof(p)); return p; }
static inline Pose measure(const Frame& bone, const Frame& e) {
    Pose m; m.valid = true;
    m.pos = toLocal(bone, sub(e.p, bone.p));
    m.r = toLocal(bone, e.r); m.u = toLocal(bone, e.u); m.a = toLocal(bone, e.a);
    return m;
}
static inline float poseDev(const Pose& a, const Pose& b) {
    return mag(sub(a.pos, b.pos)) + (1.0f - dot(a.r, b.r)) + (1.0f - dot(a.u, b.u)) + (1.0f - dot(a.a, b.a));
}
static inline Pose blend(const Pose& a, const Pose& b, float w) {
    Pose r; r.valid = true;
    r.pos = add(a.pos, mul(sub(b.pos, a.pos), w));
    const V3 rr = norm(add(a.r, mul(sub(b.r, a.r), w)));
    V3 uu = add(a.u, mul(sub(b.u, a.u), w));
    uu = norm(sub(uu, mul(rr, dot(uu, rr))));
    r.r = rr; r.u = uu; r.a = cross(rr, uu);
    return r;
}

// What the engine did with one branch (a held root / the object attached to the player):
//   raw  : placed relative to the bone as it is BEFORE Motion Matching   -> Motion Matching's change must be added
//   post : placed relative to the bone as Motion Matching left it         -> already follows, add nothing
struct Space {
    bool useRaw;            // current verdict (starts as raw: the engine knows nothing about Motion Matching)
    bool haveLearned, haveLast;
    Pose learned;           // pose in the bone frame while Motion Matching changed nothing (raw == post, so no ambiguity)
    Pose lastRaw, lastPost;
    int  frames;
    Space() : useRaw(true), haveLearned(false), haveLast(false), learned(emptyPose()), lastRaw(emptyPose()), lastPost(emptyPose()), frames(0) {}
};

static const float kCalmAngle = 0.5f, kCalmShift = 0.01f;       // Motion Matching changed (almost) nothing: raw == post
static const float kSigAngle  = 2.0f, kSigShift  = 0.03f;       // it changed enough that the two spaces are distinguishable
static const float kLearnTol  = 0.02f;                           // verdict margins (pose deviation units)
static const float kTimeTol   = 0.01f;

// root = the branch root's pose as the engine left it (before any correction). Returns the verdict.
static inline bool decide(Space& s, const Frame& boneRaw, const Frame& bonePost, const Frame& root) {
    const Pose pr = measure(boneRaw, root), pp = measure(bonePost, root);
    const float ang = angleDeg(boneRaw, bonePost), sh = shift(boneRaw, bonePost);
    if (ang < kCalmAngle && sh < kCalmShift) {
        s.learned = s.haveLearned ? blend(s.learned, pr, 0.25f) : pr;
        s.haveLearned = true;
    } else if ((ang > kSigAngle || sh > kSigShift) && s.haveLearned) {
        const float dR = poseDev(pr, s.learned), dP = poseDev(pp, s.learned);
        if (fabsf(dR - dP) > kLearnTol) s.useRaw = dR <= dP;
    } else if (s.haveLast && (ang > kSigAngle * 0.5f || sh > kSigShift * 0.5f)) {
        const float dR = poseDev(pr, s.lastRaw), dP = poseDev(pp, s.lastPost);
        if (fabsf(dR - dP) > kTimeTol) s.useRaw = dR <= dP;
    }
    s.lastRaw = pr; s.lastPost = pp; s.haveLast = true; s.frames++;
    return s.useRaw;
}

// v36.1: an object held by the hold task is placed from the hand bone of the skeleton as it was when the engine ran. That is not always
// the bone before Motion Matching ("raw"): the engine can also read the bone Motion Matching left on the PREVIOUS frame ("prev post").
// Applying the raw correction on top of a prev-post placement doubles it, which shows as jitter that follows Motion Matching's lean.
// Three hypotheses are tracked, the one in which the entity's pose in the bone frame stays most constant over time wins:
//   0 raw  (bone before MM, this frame)   -> correct by rebase(raw -> post)
//   1 prev (bone after MM, previous frame)-> correct by rebase(prevPost -> post)
//   2 post (bone after MM, this frame)    -> already right, leave alone
struct HeldSpace {
    Pose last[3]; bool haveLast[3]; float dev[3]; int choice; int frames;
    HeldSpace() : choice(0), frames(0) { for (int i = 0; i < 3; ++i) { last[i] = emptyPose(); haveLast[i] = false; dev[i] = 0.0f; } }
};
static inline int decideHeld(HeldSpace& s, const Frame* cand, const bool* ok, const Frame& root) {
    for (int i = 0; i < 3; ++i) {
        if (!ok[i]) { s.haveLast[i] = false; continue; }
        const Pose p = measure(cand[i], root);
        if (s.haveLast[i]) s.dev[i] = s.dev[i] * 0.85f + poseDev(p, s.last[i]) * 0.15f;
        s.last[i] = p; s.haveLast[i] = true;
    }
    s.frames++;
    if (s.frames < 4) return s.choice;
    int best = s.choice;
    for (int i = 0; i < 3; ++i) if (ok[i] && s.haveLast[i] && s.dev[i] < s.dev[best]) best = i;
    if (!ok[s.choice]) { s.choice = best; return s.choice; }
    const float margin = 0.004f > s.dev[s.choice] * 0.3f ? 0.004f : s.dev[s.choice] * 0.3f;
    if (best != s.choice && s.dev[s.choice] - s.dev[best] > margin) s.choice = best;
    return s.choice;
}

// v36.2: yaw (degrees, counter-clockwise seen from above) contained in the rotation that takes frame o to frame n. Exact for a pure yaw,
// and the "twist about the vertical axis" of any rotation (roll / pitch / lean are left out of it).
static inline float yawOfRebase(const Frame& o, const Frame& n) {
    const V3 ex = rebaseVec(v3(1, 0, 0), o, n), ey = rebaseVec(v3(0, 1, 0), o, n);   // columns of the world rotation o -> n
    return atan2f(ex.y - ey.x, ex.x + ey.y) * 57.29577951f;
}
// v36.2: what Motion Matching did to a bone, WITHOUT its lean / tilt: the point follows the bone's final position and its yaw, orientation keeps its own
// up axis (roll / pitch of the body are not passed on). Used for big rigid things hung on the player (grabbed vehicle): a few degrees of body lean
// is metres at the far end of a car.  p' = n.p + Rz(yaw) * (p - o.p)
static inline Frame tiltFreeRebase(const Frame& f, const Frame& o, const Frame& n) {
    return rebaseFrame(f, yawIdentity(o.p), yawFrame(n.p, yawOfRebase(o, n)));
}

} // namespace mmf
