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


// v36.3: "locked" follow for a GRABBED PED. The full bone transform (above) is right for something that really sits on a bone, but a grabbed ped
// hangs ~0.9 m away from the hand (hold offset + ped offset): Motion Matching's lean / tilt / arm swing rotates the hand by up to 40 deg and that
// lever throws the ped around, so its offset to the body keeps changing. A locked branch follows only the body-level motion:
//   yaw (rotation about the vertical)           : always, full (hip yaw / turning)
//   translation of the bone (foot-IK pelvis ...) : scaled by shiftKeep (1 = the ped stays at its offset to the drawn pelvis)
//   pitch / roll (lean forward, tilt left/right) : scaled by leanKeep  (0 = ignored, 1 = full)
// Returns the target frame n' to use instead of n in rebaseFrame(f, o, n').
struct Quat { float w, x, y, z; };
static inline Quat quatFromFrames(const Frame& o, const Frame& n) {
    // R = sum n_i (x) o_i  : the world rotation that maps o's axes onto n's axes (column-vector convention)
    const V3 no[3] = { n.r, n.u, n.a }, oo[3] = { o.r, o.u, o.a };
    float m[3][3] = {};
    for (int k = 0; k < 3; ++k) {
        const float nv[3] = { no[k].x, no[k].y, no[k].z }, ov[3] = { oo[k].x, oo[k].y, oo[k].z };
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m[i][j] += nv[i] * ov[j];
    }
    Quat q; const float tr = m[0][0] + m[1][1] + m[2][2];
    if (tr > 0.0f) { const float s = sqrtf(tr + 1.0f) * 2.0f; q.w = 0.25f * s; q.x = (m[2][1] - m[1][2]) / s; q.y = (m[0][2] - m[2][0]) / s; q.z = (m[1][0] - m[0][1]) / s; }
    else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) { const float s = sqrtf(1.0f + m[0][0] - m[1][1] - m[2][2]) * 2.0f; q.w = (m[2][1] - m[1][2]) / s; q.x = 0.25f * s; q.y = (m[0][1] + m[1][0]) / s; q.z = (m[0][2] + m[2][0]) / s; }
    else if (m[1][1] > m[2][2]) { const float s = sqrtf(1.0f + m[1][1] - m[0][0] - m[2][2]) * 2.0f; q.w = (m[0][2] - m[2][0]) / s; q.x = (m[0][1] + m[1][0]) / s; q.y = 0.25f * s; q.z = (m[1][2] + m[2][1]) / s; }
    else { const float s = sqrtf(1.0f + m[2][2] - m[0][0] - m[1][1]) * 2.0f; q.w = (m[1][0] - m[0][1]) / s; q.x = (m[0][2] + m[2][0]) / s; q.y = (m[1][2] + m[2][1]) / s; q.z = 0.25f * s; }
    const float l = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (l > 1e-9f) { q.w /= l; q.x /= l; q.y /= l; q.z /= l; }
    return q;
}
static inline Quat qmul(const Quat& a, const Quat& b) {
    Quat r; r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z; r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x; r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w; return r;
}
static inline Quat qscale(Quat q, float k) {              // rotation angle * k about the same axis
    if (q.w < 0.0f) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; }
    const float s = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z);
    if (s < 1e-7f) { Quat i = { 1, 0, 0, 0 }; return i; }
    const float ang = 2.0f * atan2f(s, q.w) * k, h = sinf(ang * 0.5f) / s;
    Quat r = { cosf(ang * 0.5f), q.x * h, q.y * h, q.z * h }; return r;
}
static inline V3 qrot(const Quat& q, const V3& v) {
    const V3 u = v3(q.x, q.y, q.z); const V3 t = mul(cross(u, v), 2.0f);
    return add(add(v, mul(t, q.w)), cross(u, t));
}
static inline Frame lockedTarget(const Frame& o, const Frame& n, float leanKeep, float shiftKeep, float yawKeep = 1.0f) {
    const Quat q = quatFromFrames(o, n);
    // swing-twist about world +Z:  q = swing * twist
    Quat tw = { q.w, 0.0f, 0.0f, q.z };
    const float tl = sqrtf(tw.w * tw.w + tw.z * tw.z);
    if (tl > 1e-7f) { tw.w /= tl; tw.z /= tl; } else { tw.w = 1.0f; tw.z = 0.0f; }
    const Quat twInv = { tw.w, 0.0f, 0.0f, -tw.z };
    const Quat swing = qmul(q, twInv);
    const Quat keep = qmul(qscale(swing, leanKeep), qscale(tw, yawKeep));   // v36.7: yaw share too (0 = the ped keeps the entity heading)
    Frame r;
    r.r = qrot(keep, o.r); r.u = qrot(keep, o.u); r.a = qrot(keep, o.a);
    r.p = add(o.p, mul(sub(n.p, o.p), shiftKeep));
    return r;
}


// v36.4: grabbed ped that is HELD BY THE HAND. The ped must follow the DRAWN hand (position), but must not inherit the hand's ROTATION: the ped hangs
// ~0.9 m from the hand, so arm swing / forearm twist / lean (up to 40 deg) would swing it by tens of centimetres and change its offset.
//   anchor   : the raw hand position A  ->  the drawn hand position (handFollow = 1; 0 = where the locked pelvis transform puts it)
//   rotation : only the locked pelvis rotation (yaw + leanKeep * tilt), applied to the ped's offset from the anchor
// rebaseFrame(f, oOut, nOut) then gives  p' = A' + R_lock * (p - A).
static inline void handLockedFrames(const Frame& pelPre, const Frame& pelPost, const Frame& handPre, const Frame& handPost,
                                    float leanKeep, float shiftKeep, float handFollow, Frame& oOut, Frame& nOut) {
    const Frame pn = lockedTarget(pelPre, pelPost, leanKeep, shiftKeep);
    const V3 a = handPre.p;
    const V3 t = rebasePoint(a, pelPre, pn);                 // where the locked body transform alone would carry the anchor
    oOut = pelPre; oOut.p = a;
    nOut = pn;     nOut.p = add(t, mul(sub(handPost.p, t), handFollow));
}

} // namespace mmf
