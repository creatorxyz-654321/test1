// Offline test for fx_world.h. 32-bit only (the game's calling conventions):
//   i686-w64-mingw32-g++ -std=c++17 -static .tools/test_fx_world.cpp -o t.exe
#include "../fx_world.h"
#include <cmath>
#include <cstdio>
using namespace fxw;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static fxb::Mat pl;
static const fxb::Mat* player() { return &pl; }
static float seen[3]; static int calls = 0; static unsigned lastArg = 0;
static bool at(float x, float y, float z) { return fabsf(seen[0]-x) < 1e-3f && fabsf(seen[1]-y) < 1e-3f && fabsf(seen[2]-z) < 1e-3f; }
static void __cdecl fLight(unsigned, unsigned x, unsigned y, unsigned z, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned) {
    unsigned q[3] = { x, y, z }; memcpy(seen, q, sizeof(q)); ++calls; }
static void __cdecl fShadow(unsigned, const float* p, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned b) { memcpy(seen, p, 12); lastArg = b; ++calls; }
static void __thiscall fSparks(void*, const float* p, const float* d, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned life) {
    memcpy(seen, p, 12); CHECK(d[2] == 1.0f); lastArg = life; ++calls; }
static void __thiscall fSmoke(void*, const float* p, const float*, unsigned, const float* m, unsigned, unsigned, unsigned, unsigned) { memcpy(seen, p, 12); CHECK(fabsf(m[4] - 0.6f) < 1e-6f); ++calls; }

int main() {
    light = fLight; shadow = fShadow; sparks = fSparks; smoke = fSmoke; getPlayer = player;
    pl = {}; pl.r[0] = 1; pl.u[1] = 1; pl.a[2] = 1;
    // volatile pointers: call the thunks the way patched game code does, through their calling convention
    decltype(&LightThunk)  volatile L = LightThunk;  decltype(&ShadowThunk) volatile S = ShadowThunk;
    decltype(&SparksThunk) volatile K = SparksThunk; decltype(&SmokeThunk)  volatile M = SmokeThunk;
    float pos[3] = { 1, 0, 0 }, up[3] = { 0, 0, 1 }, mult[7] = { 1, 1, 1, 1, 0.6f, 0, 0.01f };
    unsigned q[3]; memcpy(q, pos, sizeof(q));

    L(0, q[0], q[1], q[2], 0,0,0,0,0,0,0,0,0,0);                 // not in scripts: straight through
    CHECK(calls == 1 && count == 0);

    calls = 0; inScripts = true;
    L(0, q[0], q[1], q[2], 0,0,0,0,0,0,0,0,0,0);
    S(2, pos, 0,0,0,0, 150, 0, 0, 7);
    K(nullptr, nullptr, pos, up, 0, 10, 0,0,0, 0, 0, 99);
    M(nullptr, nullptr, pos, up, 0, mult, 0, 0, 0, 0);
    CHECK(calls == 0 && count == 4);
    float far_[3] = { 100, 0, 0 };
    S(2, far_, 0,0,0,0, 150, 0, 0, 7);                           // far from the player: straight through
    CHECK(calls == 1 && at(100, 0, 0) && count == 4);
    inScripts = false; pos[0] = 50; mult[4] = 0.6f;              // the script's variables may change: copies are used

    pl.p[0] = 10; calls = 0; flush();
    CHECK(calls == 4 && count == 0 && at(11, 0, 0) && lastArg == 99);
    calls = 0; flush(); CHECK(calls == 0);

    pos[0] = 11; inScripts = true; S(2, pos, 0,0,0,0, 150, 0, 0, 7); inScripts = false;
    pl.r[0] = 0; pl.r[1] = 1; pl.u[0] = -1; pl.u[1] = 0; flush();  // turned 90 degrees
    CHECK(at(10, 1, 0));

    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
