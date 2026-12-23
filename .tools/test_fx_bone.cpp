// Offline test for fx_bone.h  (g++ -std=c++17 -O1 .tools/test_fx_bone.cpp -o t && ./t)
#include "../fx_bone.h"
#include <cstdio>
using namespace fxb;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static Mat at(float deg, float x, float y, float z) {
    Mat m = {}; const float c = cosf(deg * 0.017453292f), s = sinf(deg * 0.017453292f);
    m.r[0] = c; m.r[1] = s; m.u[0] = -s; m.u[1] = c; m.a[2] = 1; m.p[0] = x; m.p[1] = y; m.p[2] = z; return m;
}
static bool nearPos(const Mat& m, float x, float y, float z) {
    return fabsf(m.p[0] - x) < 1e-3f && fabsf(m.p[1] - y) < 1e-3f && fabsf(m.p[2] - z) < 1e-3f;
}

int main() {
    static BoneFix fix;
    Mat bones[3] = { at(0, 10, 0, 0), at(0, 10.5f, 0, 1), at(0, 10, 0, 1.5f) };
    const Mat player = at(0, 10, 0, 0);
    Mat other = at(0, 1, 2, 3);
    Sys onBone = {}, elsewhere = {}, owned = {};
    onBone.parent = &bones[1]; elsewhere.parent = &other; owned.parent = &bones[1]; owned.sysFlags = 1;
    onBone.link0 = &elsewhere; elsewhere.link0 = &owned; owned.link1 = &elsewhere; elsewhere.link1 = &onBone;
    List list = { &onBone, &owned, 3 };

    CHECK(fix.begin(list, player, bones, 3) == 0);               // nothing recorded yet
    fix.record(player, bones, 3);
    const Mat moved = at(90, 20, 5, 0);                          // player moved and turned, skeleton is one frame old
    CHECK(fix.begin(list, moved, bones, 3) == 1);
    CHECK(onBone.parent != &bones[1] && nearPos(*onBone.parent, 20, 5.5f, 1));
    CHECK(fabsf(onBone.parent->r[1] - 1) < 1e-3f);               // rotation follows too
    CHECK(elsewhere.parent == &other && owned.parent == &bones[1]);
    fix.end(list);
    CHECK(onBone.parent == &bones[1]);

    fix.record(moved, bones, 3);                                 // skeleton not rebuilt: old record must survive
    CHECK(fix.begin(list, moved, bones, 3) == 1 && nearPos(*onBone.parent, 20, 5.5f, 1));
    Mat* swapped = onBone.parent;
    List destroyed = { &elsewhere, &owned, 2 };                  // the update destroyed the system
    elsewhere.link1 = nullptr;
    fix.end(destroyed);
    CHECK(onBone.parent == swapped);                             // freed memory is not written

    CHECK(fix.begin(list, moved, bones + 1, 2) == 0);            // model changed
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
