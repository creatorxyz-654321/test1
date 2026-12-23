// =============================================================================
//  keep_held.h  --  09A0 objects that stay on the player's bone.
//
//  The game keeps a held object in a ped TASK. Events (hits, falls, jumps, task clears) abort it and drop the object, and
//  another hold (070A) competes for the same task slot. For the call form
//      09A0: player, object, offset, bone, 16, "NULL", "NULL", -1
//  no task is created: this file remembers the object and places it on the bone itself every frame, the same way the
//  game's translation-only hold does (bone rotation, offset in bone space).
//  Let go with 0682 (detach object) or by deleting the object. Attaching it elsewhere or holding it with 070A also releases it.
//  All other 09A0 calls go to the game unchanged.
// =============================================================================
#pragma once
#include "plugin.h"
#include "CPools.h"
#include "CPlayerPed.h"
#include "CPedIntelligence.h"
#include "CTaskSimpleHoldEntity.h"
#include "CObject.h"
#include "fx_bone.h"            // Mat, fromLocal (maths only)
#include <cstring>
#include <vector>

namespace keep {

struct Item { int handle; int bone; float off[3]; float fromPlayer[3]; bool placed; };
static std::vector<Item> items;
static bool enabled = true, installed = false;
static unsigned taken = 0, released = 0;                    // for the log

typedef char (__thiscall *Handler)(void* script, unsigned opcode);
static Handler next09 = nullptr, next06 = nullptr;          // whatever handled these opcodes before (game or CLEO)

static unsigned& flagsOf(CEntity* e) {                      // CEntity::m_nFlags follows m_pRwObject; bit 0 = uses collision
    return *reinterpret_cast<unsigned*>(reinterpret_cast<char*>(&e->m_pRwObject) + sizeof(void*));
}

static CObject* FromHandle(int handle) {
    auto* pool = CPools::ms_pObjectPool;
    if (!pool) return nullptr;
    for (int i = 0; i < pool->m_nSize; ++i) {
        CObject* o = pool->GetAt(i);
        if (o && CPools::GetObjectRef(o) == handle) return o;
    }
    return nullptr;
}

static bool HeldByTask(CPlayerPed* pl, CObject* o) {
    if (!pl->m_pIntelligence) return false;
    CTaskSimpleHoldEntity* t = pl->m_pIntelligence->GetTaskHold(false);
    if (!t) t = pl->m_pIntelligence->GetTaskHold(true);
    return t && t->m_pEntityToHold == (CEntity*)o;
}

static void Release(size_t i, bool giveBackCollision) {
    if (giveBackCollision)
        if (CObject* o = FromHandle(items[i].handle)) flagsOf(o) |= 1u;
    items.erase(items.begin() + i);
    ++released;
}

// The bone's current world matrix.
static const fxb::Mat* Bone(CPlayerPed* pl, int bone) {
    if (!pl->m_pRwObject || bone < 0 || bone >= 19 || !pl->m_apBones[bone]) return nullptr;
    struct Hier { int flags; int numNodes; const fxb::Mat* matrices; };
    Hier* h = reinterpret_cast<Hier* (__cdecl*)(void*)>((uintptr_t)0x734A40)(pl->m_pRwObject);   // GetAnimHierarchyFromSkinClump
    if (!h || !h->matrices) return nullptr;
    const int idx = reinterpret_cast<int (__cdecl*)(Hier*, int)>((uintptr_t)0x7C51A0)(h, (int)pl->m_apBones[bone]->m_nNodeId);  // RpHAnimIDGetIndex
    return idx >= 0 && idx < h->numNodes ? h->matrices + idx : nullptr;
}

static void Move(CObject* o, CPlayerPed* pl) {
    o->m_nAreaCode = pl->m_nAreaCode;
    o->m_vecMoveSpeed = CVector(0.0f, 0.0f, 0.0f);
    o->m_vecTurnSpeed = CVector(0.0f, 0.0f, 0.0f);
    if (o->m_pRwObject) { o->UpdateRwMatrix(); o->UpdateRwFrame(); }
    o->RemoveAndAdd();                                      // world sector, for the visibility scan
}

// Before the visibility scan: near where it will be drawn (the skeleton is not rebuilt yet).
static void EarlyPlace() {
    CPlayerPed* pl = FindPlayerPed(-1);
    if (!pl || !enabled) return;
    const CVector p = pl->GetPosition();
    for (const Item& it : items) {
        CObject* o = it.placed ? FromHandle(it.handle) : nullptr;
        if (!o || !o->m_matrix || o->m_pAttachedTo) continue;
        o->m_matrix->pos = CVector(p.x + it.fromPlayer[0], p.y + it.fromPlayer[1], p.z + it.fromPlayer[2]);
        Move(o, pl);
    }
}

// At render time: the skeleton is the one that is about to be drawn.
static void Place() {
    if (items.empty()) return;
    CPlayerPed* pl = FindPlayerPed(-1);
    for (size_t i = items.size(); i-- > 0; ) {
        Item& it = items[i];
        CObject* o = FromHandle(it.handle);
        if (!o || !o->m_matrix) { Release(i, false); continue; }                     // deleted
        if (!pl) continue;
        if (!enabled || pl->m_fHealth <= 0.0f) { Release(i, true); continue; }
        if (o->m_pAttachedTo || HeldByTask(pl, o)) { Release(i, false); continue; }  // the script gave it to something else
        const fxb::Mat* b = Bone(pl, it.bone);
        if (!b) continue;
        fxb::Mat w = *b;
        float d[3];
        fxb::fromLocal(*b, it.off, d);
        for (int c = 0; c < 3; ++c) w.p[c] += d[c];
        o->m_matrix->right = CVector(w.r[0], w.r[1], w.r[2]);
        o->m_matrix->up    = CVector(w.u[0], w.u[1], w.u[2]);
        o->m_matrix->at    = CVector(w.a[0], w.a[1], w.a[2]);
        o->m_matrix->pos   = CVector(w.p[0], w.p[1], w.p[2]);
        flagsOf(o) &= ~1u;                                  // no collision while carried
        const CVector p = pl->GetPosition();
        it.fromPlayer[0] = w.p[0] - p.x; it.fromPlayer[1] = w.p[1] - p.y; it.fromPlayer[2] = w.p[2] - p.z;
        it.placed = true;
        Move(o, pl);
    }
}

// ---------------------------------------------------------------- script side
static unsigned char*& Ip(void* script) { return *reinterpret_cast<unsigned char**>(static_cast<char*>(script) + 0x14); }
static void Collect(void* script, short n) { reinterpret_cast<void (__thiscall*)(void*, short)>((uintptr_t)0x464080)(script, n); }
static void ReadText(void* script, char* out, unsigned char len) {
    reinterpret_cast<void (__thiscall*)(void*, char*, unsigned char)>((uintptr_t)0x463D50)(script, out, len);
}

// True if this 09A0 was taken over (the instruction pointer is then past it); otherwise the pointer is where it was.
static bool Take(void* script) {
    CPlayerPed* pl = FindPlayerPed(-1);
    if (!enabled || !pl) return false;
    const int* params = reinterpret_cast<const int*>((uintptr_t)0xA43C78);
    unsigned char* const start = Ip(script);

    Collect(script, 7);                                     // ped, object, x, y, z, bone, flags
    const int ped = params[0], handle = params[1], bone = params[5], flags = params[6];
    float off[3];
    memcpy(off, params + 2, sizeof(off));
    CObject* o = ped == CPools::GetPedRef(pl) ? FromHandle(handle) : nullptr;
    if (!o || !o->m_matrix || o->m_pAttachedTo || flags != 16 || bone < 0 || bone >= 19 || HeldByTask(pl, o)) { Ip(script) = start; return false; }

    char anim[24] = {}, ifp[24] = {};
    ReadText(script, anim, 16);
    ReadText(script, ifp, 16);
    Collect(script, 1);                                     // time
    if (_stricmp(anim, "NULL") != 0 || params[0] != -1) { Ip(script) = start; return false; }

    for (size_t i = items.size(); i-- > 0; ) {
        if (items[i].handle == handle) items.erase(items.begin() + i);
        else if (items[i].bone == bone) Release(i, true);   // one object per bone
    }
    Item it = {};
    it.handle = handle; it.bone = bone; memcpy(it.off, off, sizeof(off));
    items.push_back(it);
    flagsOf(o) &= ~1u;
    ++taken;
    return true;
}

static char __fastcall Hook09(void* script, void*, unsigned opcode) {      // opcodes 2400-2499
    if (opcode == 0x09A0 && Take(script)) return 0;                        // 0 = continue with the next command
    return next09(script, opcode);
}

static char __fastcall Hook06(void* script, void*, unsigned opcode) {      // opcodes 1600-1699
    if (opcode == 0x0682 && !items.empty()) {                              // detach: its first parameter is the object
        unsigned char* const start = Ip(script);
        Collect(script, 1);
        const int handle = *reinterpret_cast<const int*>((uintptr_t)0xA43C78);
        Ip(script) = start;
        for (size_t i = items.size(); i-- > 0; ) if (items[i].handle == handle) Release(i, true);
    }
    return next06(script, opcode);
}

// Called from the first script frame, when CLEO has already put its own table in place. 0x469FEE holds the table's address.
static bool Install() {
    if (installed) return next09 != nullptr;
    installed = true;
    Handler* table = *reinterpret_cast<Handler**>((uintptr_t)0x469FEE);
    DWORD old = 0;
    if (!table || !VirtualProtect(table, 27 * sizeof(Handler), PAGE_EXECUTE_READWRITE, &old)) return false;
    if (table[24] && table[16]) {
        next09 = table[24]; next06 = table[16];
        table[24] = reinterpret_cast<Handler>(&Hook09);
        table[16] = reinterpret_cast<Handler>(&Hook06);
    }
    VirtualProtect(table, 27 * sizeof(Handler), old, &old);
    return next09 != nullptr;
}

static void Reset() { items.clear(); }                      // new game / load: the handles mean nothing any more

} // namespace keep
