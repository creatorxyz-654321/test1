// Offline test for fx_blood.h (32-bit): i686-w64-mingw32-g++ -std=c++17 -static .tools/test_fx_blood.cpp -o t.exe
#include "../fx_blood.h"
#include <cmath>
#include <cstdio>
static int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
static fxb::Mat pl;
static const fxb::Mat* player() { return &pl; }
static float seenX = 0; static int calls = 0; static bool watched = false;
static void __thiscall fake(void*, const float* p, const float*, unsigned amount, unsigned) { seenX = p[0]; watched = fxw::inScripts; CHECK(amount == 20); ++calls; }

int main() {
    fxblood::blood = fake; fxw::getPlayer = player;
    pl = {}; pl.r[0] = 1; pl.u[1] = 1; pl.a[2] = 1;
    decltype(&fxblood::Thunk) volatile T = fxblood::Thunk;
    float pos[3] = { 1, 0, 0 }, dir[3] = { 0, 0, 0 }, far_[3] = { 100, 0, 0 };
    fxw::inScripts = true;
    T(nullptr, nullptr, pos, dir, 20, 0);
    CHECK(calls == 0 && fxblood::count == 1);
    T(nullptr, nullptr, far_, dir, 20, 0);
    CHECK(calls == 1 && !watched && fxw::inScripts);
    fxblood::enabled = false; fxw::enabled = true;
    T(nullptr, nullptr, pos, dir, 20, 0);                    // switched off: original call, unwatched
    CHECK(calls == 2 && !watched && fxblood::count == 1);
    fxw::inScripts = false; fxblood::enabled = true;
    pl.p[0] = 10; fxblood::flush();
    CHECK(calls == 3 && fabsf(seenX - 11) < 1e-3f && fxblood::count == 0);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
