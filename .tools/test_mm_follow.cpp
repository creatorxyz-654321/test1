// Offline test for mm_follow.h  (g++ -std=c++17 -O1 tools/test_mm_follow.cpp -I. -o t && ./t)
#include "../mm_follow.h"
#include <cstdio>
#include <cstdlib>
using namespace mmf;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static Frame rotZ(float deg) {
    const float c = cosf(deg * 0.017453292f), s = sinf(deg * 0.017453292f);
    Frame f; f.r = v3(c, s, 0); f.u = v3(-s, c, 0); f.a = v3(0, 0, 1); f.p = v3(0, 0, 0); return f;
}
static Frame compose(const Frame& local, const Frame& parent) {          // local pose inside parent -> world
    Frame w;
    w.r = fromLocal(parent, local.r); w.u = fromLocal(parent, local.u); w.a = fromLocal(parent, local.a);
    w.p = add(parent.p, fromLocal(parent, local.p));
    return w;
}
static Frame fromPose(const Pose& p) { Frame f; f.r = p.r; f.u = p.u; f.a = p.a; f.p = p.pos; return f; }
// world rotation about a pivot applied to a frame
static Frame worldRotate(const Frame& f, float deg, const V3& c) {
    const Frame R = rotZ(deg);
    Frame o; o.r = R.r; o.u = R.u; o.a = R.a; o.p = v3(0, 0, 0);
    Frame r;
    r.r = fromLocal(R, v3(f.r.x, f.r.y, f.r.z));    // rotating a vector about +Z: v' = R * v  (R rows are the images of the axes)
    r.u = fromLocal(R, v3(f.u.x, f.u.y, f.u.z));
    r.a = fromLocal(R, v3(f.a.x, f.a.y, f.a.z));
    r.p = add(c, fromLocal(R, sub(f.p, c)));
    (void)o; return r;
}
static float frand() { return (float)rand() / RAND_MAX * 2.0f - 1.0f; }
static float frameDev(const Frame& a, const Frame& b) { return mag(sub(a.p, b.p)) + (1 - dot(a.r, b.r)) + (1 - dot(a.u, b.u)) + (1 - dot(a.a, b.a)); }

int main() {
    srand(7);
    // 1. rebase == rotation about the pivot, for any bone frame and any point
    for (int t = 0; t < 200; ++t) {
        Frame bone = rotZ(frand() * 180.0f); bone.p = v3(frand() * 50, frand() * 50, frand() * 5);
        const V3 piv = v3(bone.p.x + frand(), bone.p.y + frand(), bone.p.z + frand());
        const float deg = frand() * 90.0f;
        const Frame post = worldRotate(bone, deg, piv);
        const V3 pt = v3(bone.p.x + frand() * 2, bone.p.y + frand() * 2, bone.p.z + frand() * 2);
        const V3 want = worldRotate([&] { Frame f = bone; f.p = pt; return f; }(), deg, piv).p;
        const V3 got = rebasePoint(pt, bone, post);
        CHECK(mag(sub(want, got)) < 1e-3f, "rebase point err %f", mag(sub(want, got)));
    }
    // 2. scaled / sheared bone matrix is orthonormalised
    { float m[16] = { 2, 0, 0, 0,  0.3f, 2, 0, 0,  0, 0, 2, 0,  1, 2, 3, 1 }; Frame f;
      CHECK(frameFromMatrix(m, f), "frameFromMatrix");
      CHECK(fabsf(mag(f.r) - 1) < 1e-4f && fabsf(mag(f.u) - 1) < 1e-4f && fabsf(dot(f.r, f.u)) < 1e-4f, "ortho"); }
    { float m[16] = { 0 }; Frame f; CHECK(!frameFromMatrix(m, f), "zero matrix must be rejected"); }
    { float m[16] = { 1,0,0,0, 0,1,0,0, 0,0,1,0, NAN,0,0,1 }; Frame f; CHECK(!frameFromMatrix(m, f), "NaN rejected"); }

    // 3. engine-space detection. Scenario generator: pelvis walks, Motion Matching yaw (about a moving pivot) calm -> ramp -> hold.
    struct Mode { const char* name; int kind; };      // 0 raw, 1 post(prev frame), 2 attached to player matrix (not the bone)
    const Mode modes[] = { { "engine=raw bone", 0 }, { "engine=post(prev) bone", 1 }, { "engine=player matrix", 2 } };
    for (const Mode& md : modes) {
        Space sp;
        Pose grip; grip.valid = true; grip.pos = v3(0.05f, 0.65f, 0.1f); grip.r = v3(1, 0, 0); grip.u = v3(0, 1, 0); grip.a = v3(0, 0, 1);
        Frame prevPost = rotZ(0); bool havePrev = false;
        int wrongAfterRamp = 0, framesAfter = 0; float worstErr = 0;
        for (int f = 0; f < 140; ++f) {
            const float yaw = f < 20 ? 0.0f : (f < 60 ? (f - 20) * 1.0f : 40.0f);                // deg of MM yaw
            Frame player = rotZ(f * 0.5f); player.p = v3(f * 0.12f, f * 0.03f, 0);                 // heading + travel
            Frame raw = player; raw.p = add(player.p, v3(0, 0, 0.02f * sinf(f * 0.4f)));           // pelvis sways a little (animation)
            const V3 piv = add(raw.p, v3(0.1f, 0.0f, -0.9f));                                      // pivot near the planted foot
            const Frame post = worldRotate(raw, yaw, piv);
            if (!havePrev) { prevPost = post; havePrev = true; }
            Frame root;
            if (md.kind == 0) root = compose(fromPose(grip), raw);
            else if (md.kind == 1) root = compose(fromPose(grip), prevPost);
            else { Frame pl = player; root = compose(fromPose(grip), pl); }
            const bool useRaw = decide(sp, raw, post, root);
            Frame fin = root; if (useRaw) fin = rebaseFrame(root, raw, post);
            // truth: what Motion Matching's body did to everything that is rigidly on the bone / body
            Frame truth;
            if (md.kind == 2) truth = worldRotate(compose(fromPose(grip), player), yaw, piv);      // body root frame carried by MM
            else truth = compose(fromPose(grip), post);
            if (f >= 60) { if (md.kind == 1) { CHECK(frameDev(fin, root) < 1e-6f, "post-space entity must be left untouched"); worstErr = fmaxf(worstErr, 0.0f); } framesAfter++; if ((md.kind == 0 || md.kind == 2) != useRaw) wrongAfterRamp++; if (md.kind != 1) worstErr = fmaxf(worstErr, frameDev(fin, truth)); }
            prevPost = post;
        }
        printf("%-26s wrong verdicts after ramp %d/%d, worst final error %.4f\n", md.name, wrongAfterRamp, framesAfter, worstErr);
        CHECK(wrongAfterRamp == 0, "%s: verdict wrong", md.name);
        CHECK(worstErr < 0.02f, "%s: final pose error %.4f", md.name, worstErr);
    }
    // v36: yawFrame / yawIdentity rotate a frame counter-clockwise about the vertical line through the pivot
    for (int t = 0; t < 200; ++t) {
        const V3 piv = v3(frand() * 20, frand() * 20, frand() * 3);
        const float deg = frand() * 120.0f;
        Frame f = rotZ(frand() * 180.0f); f.p = v3(frand() * 20, frand() * 20, frand() * 3);
        const Frame got = rebaseFrame(f, yawIdentity(piv), yawFrame(piv, deg));
        const Frame want = worldRotate(f, deg, piv);
        CHECK(frameDev(got, want) < 1e-3f, "yaw rebase deviates %.5f", frameDev(got, want));
    }
    // v36.1: decideHeld finds which version of the hand bone the engine used (0 raw, 1 previous post, 2 post), including lean-sized corrections
    for (int truth = 0; truth < 3; ++truth) {
        HeldSpace hs; int wrong = 0, total = 0;
        Frame prevPost = rotZ(0); prevPost.p = v3(0, 0, 1);
        Frame k = rotZ(30.0f); k.p = v3(0.1f, 0.3f, -0.6f);
        float yaw = 0, sway = 0;
        for (int t = 0; t < 400; ++t) {
            yaw += 1.5f * sinf(t * 0.07f) + frand() * 0.4f;
            Frame raw = rotZ(yaw); raw.p = v3(t * 0.03f, 0.2f * sinf(t * 0.05f), 1.0f);
            sway = 12.0f * sinf(t * 0.21f);                              // Motion Matching's lean change this frame
            Frame post = worldRotate(raw, sway, v3(raw.p.x, raw.p.y, raw.p.z - 0.5f));
            Frame engineBone = truth == 0 ? raw : truth == 1 ? prevPost : post;
            Frame root = rebaseFrame(k, yawIdentity(v3(0, 0, 0)), engineBone);
            Frame cand[3] = { raw, prevPost, post };
            bool ok[3] = { true, t > 0, true };
            const int ch = decideHeld(hs, cand, ok, root);
            if (t > 40) { total++; if (ch != truth) wrong++; }
            prevPost = post;
        }
        printf("decideHeld truth=%d wrong %d/%d\n", truth, wrong, total);
        CHECK(wrong == 0, "decideHeld truth %d wrong %d", truth, wrong);
    }
    // v36.2: unmeasure inverts measure; yawOnlyPair keeps yaw + shift and drops pitch / roll
    for (int t = 0; t < 200; ++t) {
        Frame bone = rotZ(frand() * 180.0f); bone.p = v3(frand() * 9, frand() * 9, frand() * 3);
        Frame e = rotZ(frand() * 180.0f); e.p = v3(frand() * 9, frand() * 9, frand() * 3);
        const Frame back = unmeasure(bone, measure(bone, e));
        CHECK(frameDev(back, e) < 1e-3f, "unmeasure deviates %.5f", frameDev(back, e));
    }
    {
        Frame o = rotZ(0); o.p = v3(1, 2, 3);
        Frame n = worldRotate(o, 25.0f, v3(1, 2, 2));                       // pure yaw about a vertical axis
        Frame oy, ny; yawOnlyPair(o, n, oy, ny);
        Frame probe = rotZ(40.0f); probe.p = v3(2, 2, 3);
        CHECK(frameDev(rebaseFrame(probe, oy, ny), rebaseFrame(probe, o, n)) < 1e-3f, "yaw-only must equal the full change for a pure yaw");
        Frame o2 = rotZ(0); o2.p = v3(0, 0, 1);
        Frame n2 = o2; n2.p = v3(0.1f, 0, 1);                               // shift only
        n2.u = norm(v3(0, 0.9397f, 0.3420f)); n2.a = cross(n2.r, n2.u);       // 20 degrees of lean about x
        yawOnlyPair(o2, n2, oy, ny);
        Frame vert = rotZ(0); vert.p = v3(0, 0, 2);
        Frame moved = rebaseFrame(vert, oy, ny);
        CHECK(fabsf(moved.a.z - 1.0f) < 1e-3f, "lean must be dropped (at.z %.4f)", moved.a.z);
    }
    printf(fails ? "\n%d FAILURES\n" : "\nall tests passed\n", fails);
    return fails ? 1 : 0;
}
