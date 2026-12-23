// =============================================================================
//  keep_070a.h  --  070A objects (player and NPC) stay on the bone, also through 0A1A.
//
//  070A keeps the object in the actor's secondary partial-anim TASK slot. 0A1A (play secondary animation) uses the same
//  slot, so it replaces the hold and the object is lost. For the call form
//      070A: actor, object, offset, bone, 16, "NULL", "NULL", time
//  no task is created; this file places the object on the bone every frame.
//  GrabPed looks for the hand object in the player's hold task, so main.cpp also asks PlayerRoot() here. A hand object
//  with something attached to it is placed BEFORE the grabbed-ped / Motion Matching steps, like the game's own hold.
//  Let go with 0682, 0687 / 0792 (clear the actor's tasks), 070A with object -1, or by deleting the object.
// =============================================================================
#pragma once
#include "keep_held.h"      // script reading, object lookup (an object handed to an NPC leaves its list)
#include "CPed.h"

namespace keep070 {

struct Item {
    int handle, actor, bone;
    float off[3];
    fxb::Mat local, lastBone, lastActor;    // bone pose relative to the actor, and what it was taken from
    bool haveLocal, placed;
    float fromActor[3];
};
static std::vector<Item> items;
static bool enabled = true, installed = false;
static unsigned taken = 0, released = 0;
static keep::Handler next18 = nullptr, next06 = nullptr, next19 = nullptr;

static void Release(size_t i, bool giveBackCollision) {
    if (giveBackCollision)
        if (CObject* o = keep::FromHandle(items[i].handle)) keep::flagsOf(o) |= 1u;
    items.erase(items.begin() + i);
    ++released;
}

static void Forget(int handle, bool giveBackCollision) {
    for (size_t i = items.size(); i-- > 0; ) if (items[i].handle == handle) Release(i, giveBackCollision);
}

static CPed* Actor(int handle) {
    CPed* p = CPools::GetPed(handle);
    return p && p->m_matrix ? p : nullptr;
}

static void DropActorItems(int actor) {
    for (size_t i = items.size(); i-- > 0; ) {
        if (items[i].actor != actor) continue;
        CObject* o = keep::FromHandle(items[i].handle);
        CPed* ped = Actor(actor);
        if (o && o->m_matrix && ped) {
            const CVector p = ped->GetPosition();
            o->m_matrix->pos = CVector(p.x, p.y, p.z - 0.9f);
            if (o->m_pRwObject) { o->UpdateRwMatrix(); o->UpdateRwFrame(); }
            o->RemoveAndAdd();
        }
        Release(i, true);
    }
}

static bool HasRiders(const CEntity* o) {
    if (auto* pool = CPools::ms_pPedPool)
        for (int i = 0; i < pool->m_nSize; ++i) { CPed* p = pool->GetAt(i); if (p && p->m_pAttachedTo == o) return true; }
    if (auto* pool = CPools::ms_pVehiclePool)
        for (int i = 0; i < pool->m_nSize; ++i) { CVehicle* v = pool->GetAt(i); if (v && v->m_pAttachedTo == o) return true; }
    if (auto* pool = CPools::ms_pObjectPool)
        for (int i = 0; i < pool->m_nSize; ++i) { CObject* c = pool->GetAt(i); if (c && c->m_pAttachedTo == o) return true; }
    return false;
}

// The player's kept object that stands in for the hold task: the one carrying something, else the first.
static CObject* PlayerRoot(int* bone = nullptr) {
    CPlayerPed* pl = FindPlayerPed(-1);
    if (!pl || !enabled || items.empty()) return nullptr;
    const int me = CPools::GetPedRef(pl);
    CObject* first = nullptr; int firstBone = -1;
    for (const Item& it : items) {
        if (it.actor != me) continue;
        CObject* o = keep::FromHandle(it.handle);
        if (!o) continue;
        if (HasRiders(o)) { if (bone) *bone = it.bone; return o; }
        if (!first) { first = o; firstBone = it.bone; }
    }
    if (bone) *bone = firstBone;
    return first;
}

static bool IsPlayers(const CEntity* e) {
    CPlayerPed* pl = FindPlayerPed(-1);
    if (!pl || items.empty()) return false;
    const int me = CPools::GetPedRef(pl);
    for (const Item& it : items)
        if (it.actor == me && (const CEntity*)keep::FromHandle(it.handle) == e) return true;
    return false;
}

// The bone's world matrix for this frame. A ped that is not drawn keeps an old skeleton, so the pose relative to the ped
// is remembered and applied to where the ped is now.
static bool Bone(CPed* ped, Item& it, fxb::Mat& out) {
    const fxb::Mat& actor = *reinterpret_cast<const fxb::Mat*>(ped->m_matrix);
    if (!ped->m_pRwObject || !ped->m_apBones[it.bone]) return false;
    struct Hier { int flags; int numNodes; const fxb::Mat* matrices; };
    Hier* h = reinterpret_cast<Hier* (__cdecl*)(void*)>((uintptr_t)0x734A40)(ped->m_pRwObject);
    if (!h || !h->matrices) return false;
    const int idx = reinterpret_cast<int (__cdecl*)(Hier*, int)>((uintptr_t)0x7C51A0)(h, (int)ped->m_apBones[it.bone]->m_nNodeId);
    if (idx < 0 || idx >= h->numNodes) return false;
    const fxb::Mat& b = h->matrices[idx];

    const bool stale = it.haveLocal && !memcmp(&b, &it.lastBone, sizeof(b)) && memcmp(&actor, &it.lastActor, sizeof(actor));
    if (!stale) {
        const float d[3] = { b.p[0] - actor.p[0], b.p[1] - actor.p[1], b.p[2] - actor.p[2] };
        if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < 9.0f) {
            it.local = b;
            fxb::toLocal(actor, b.r, it.local.r); fxb::toLocal(actor, b.u, it.local.u);
            fxb::toLocal(actor, b.a, it.local.a); fxb::toLocal(actor, d, it.local.p);
            it.lastBone = b; it.lastActor = actor; it.haveLocal = true;
            out = b;
            return true;
        }
    }
    if (!it.haveLocal) return false;
    out = it.local;
    fxb::fromLocal(actor, it.local.r, out.r); fxb::fromLocal(actor, it.local.u, out.u);
    fxb::fromLocal(actor, it.local.a, out.a); fxb::fromLocal(actor, it.local.p, out.p);
    for (int c = 0; c < 3; ++c) out.p[c] += actor.p[c];
    return true;
}

static void Move(CObject* o, CPed* ped) {
    o->m_nAreaCode = ped->m_nAreaCode;
    o->m_vecMoveSpeed = CVector(0.0f, 0.0f, 0.0f);
    o->m_vecTurnSpeed = CVector(0.0f, 0.0f, 0.0f);
    if (o->m_pRwObject) { o->UpdateRwMatrix(); o->UpdateRwFrame(); }
    o->RemoveAndAdd();
}

static void EarlyPlace() {
    for (const Item& it : items) {
        CObject* o = it.placed ? keep::FromHandle(it.handle) : nullptr;
        CPed* ped = Actor(it.actor);
        if (!enabled || !ped || !o || !o->m_matrix || o->m_pAttachedTo) continue;
        const CVector p = ped->GetPosition();
        o->m_matrix->pos = CVector(p.x + it.fromActor[0], p.y + it.fromActor[1], p.z + it.fromActor[2]);
        Move(o, ped);
    }
}

// early: the player's objects that carry something (before the grabbed-ped steps). Otherwise: all the rest.
static void Place(bool early) {
    for (size_t i = items.size(); i-- > 0; ) {
        Item& it = items[i];
        CObject* o = keep::FromHandle(it.handle);
        if (!o || !o->m_matrix) { Release(i, false); continue; }
        bool takenOver = o->m_pAttachedTo != nullptr;
        for (const keep::Item& k : keep::items) takenOver = takenOver || k.handle == it.handle;     // the player's 09A0 has it
        CPlayerPed* pl = FindPlayerPed(-1);
        if (takenOver || (pl && keep::HeldByTask(pl, o))) { Release(i, false); continue; }
        CPed* ped = Actor(it.actor);
        if (!enabled || !ped || ped->m_fHealth <= 0.0f) { Release(i, true); continue; }            // gone or dead: let go
        if ((ped == pl && HasRiders(o)) != early) continue;
        fxb::Mat w;
        if (!Bone(ped, it, w)) continue;
        float d[3];
        fxb::fromLocal(w, it.off, d);
        for (int c = 0; c < 3; ++c) w.p[c] += d[c];
        o->m_matrix->right = CVector(w.r[0], w.r[1], w.r[2]);
        o->m_matrix->up    = CVector(w.u[0], w.u[1], w.u[2]);
        o->m_matrix->at    = CVector(w.a[0], w.a[1], w.a[2]);
        o->m_matrix->pos   = CVector(w.p[0], w.p[1], w.p[2]);
        keep::flagsOf(o) &= ~1u;
        const CVector p = ped->GetPosition();
        it.fromActor[0] = w.p[0] - p.x; it.fromActor[1] = w.p[1] - p.y; it.fromActor[2] = w.p[2] - p.z;
        it.placed = true;
        Move(o, ped);
    }
}

// True if this 070A was taken over; otherwise the instruction pointer is where it was.
static bool Take(void* script) {
    const int* params = reinterpret_cast<const int*>((uintptr_t)0xA43C78);
    unsigned char* const start = keep::Ip(script);
    keep::Collect(script, 7);                               // actor, object, x, y, z, bone, flags
    const int actor = params[0], handle = params[1], bone = params[5], flags = params[6];
    float off[3];
    memcpy(off, params + 2, sizeof(off));
    auto pass = [&] { keep::Ip(script) = start; return false; };

    CPlayerPed* pl = FindPlayerPed(-1);
    CPed* ped = Actor(actor);
    if (handle == -1) { DropActorItems(actor); return pass(); }
    CObject* o = keep::FromHandle(handle);
    if (!enabled || !ped || !o || !o->m_matrix || o->m_pAttachedTo || flags != 16 || bone < 0 || bone >= 19) return pass();
    CTaskSimpleHoldEntity* t = ped->m_pIntelligence ? ped->m_pIntelligence->GetTaskHold(false) : nullptr;
    if (t && t->m_pEntityToHold == (CEntity*)o) return pass();                                  // already in the game's task

    char anim[24] = {}, ifp[24] = {};
    keep::ReadText(script, anim, 16);
    keep::ReadText(script, ifp, 16);
    keep::Collect(script, 1);                               // time
    if (_stricmp(anim, "NULL") != 0) return pass();

    for (size_t i = items.size(); i-- > 0; ) {
        if (items[i].handle == handle) items.erase(items.begin() + i);                          // re-issued: replace quietly
        else if (items[i].actor == actor && items[i].bone == bone) Release(i, true);            // one object per bone
    }
    for (size_t i = keep::items.size(); i-- > 0; )                                             // handed over from the player's 09A0
        if (keep::items[i].handle == handle) keep::items.erase(keep::items.begin() + i);
    Item it = {};
    it.handle = handle; it.actor = actor; it.bone = bone; memcpy(it.off, off, sizeof(off));
    items.push_back(it);
    keep::flagsOf(o) &= ~1u;
    ++taken;
    return true;
}

static char __fastcall Hook18(void* script, void*, unsigned opcode) {      // opcodes 1800-1899
    if (opcode == 0x070A && Take(script)) return 0;
    return next18(script, opcode);
}

// The first parameter of the command, leaving the instruction pointer where it was.
static int Peek(void* script) {
    unsigned char* const start = keep::Ip(script);
    keep::Collect(script, 1);
    const int v = *reinterpret_cast<const int*>((uintptr_t)0xA43C78);
    keep::Ip(script) = start;
    return v;
}

static char __fastcall Hook06(void* script, void*, unsigned opcode) {      // 0682 detach object, 0687 clear tasks
    if (!items.empty()) {
        if (opcode == 0x0682) Forget(Peek(script), true);
        else if (opcode == 0x0687) DropActorItems(Peek(script));
    }
    return next06(script, opcode);
}

static char __fastcall Hook19(void* script, void*, unsigned opcode) {      // 0792 clear tasks immediately
    if (opcode == 0x0792 && !items.empty()) DropActorItems(Peek(script));
    return next19(script, opcode);
}

static bool Install() {
    if (installed) return next18 != nullptr;
    installed = true;
    keep::Handler* table = *reinterpret_cast<keep::Handler**>((uintptr_t)0x469FEE);
    DWORD old = 0;
    if (!table || !VirtualProtect(table, 27 * sizeof(keep::Handler), PAGE_EXECUTE_READWRITE, &old)) return false;
    if (table[18] && table[16] && table[19]) {
        next18 = table[18]; next06 = table[16]; next19 = table[19];
        table[18] = reinterpret_cast<keep::Handler>(&Hook18);
        table[16] = reinterpret_cast<keep::Handler>(&Hook06);
        table[19] = reinterpret_cast<keep::Handler>(&Hook19);
    }
    VirtualProtect(table, 27 * sizeof(keep::Handler), old, &old);
    return next18 != nullptr;
}

static void Reset() { items.clear(); }

} // namespace keep070
