#include "plugin.h"
#include "common.h"
#include "CTimer.h"
#include "CWorld.h"
#include "CObject.h"
#include "CVehicle.h"
#include "CPed.h"
#include "CPlayerPed.h"
#include "CPools.h"
#include "CCoronas.h"
#include "CRegisteredCorona.h"
#include <unordered_set>
#include <unordered_map>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cmath>

using namespace plugin;

class AttachSync {
    static constexpr int   kMaxDepth       = 8;
    static constexpr int   kMaxCoronas     = 64;
    static constexpr bool  kFixOccupants   = true;
    static constexpr float kHeldRootRadius = 4.0f;    // held root must be this close to the player's previous position
    static constexpr float kMinStep        = 0.01f;
    static constexpr float kMaxStep        = 500.0f;  // ignore teleports
    static constexpr float kCoronaTolAbs   = 0.05f;
    static constexpr float kCoronaTolRel   = 0.15f;

    struct Stats {
        unsigned triggers = 0;
        unsigned resynced = 0, moved = 0; float maxMoved = 0.0f;
        unsigned heldRoots = 0, heldChildren = 0, heldPeds = 0; float maxShift = 0.0f;
        unsigned occupantsMoved = 0;
        unsigned objsAttached = 0, vehsAttached = 0, pedsAttached = 0;
        unsigned coronaRaw = 0, coronaBound = 0, coronaShifted = 0;
        unsigned evScripts = 0, evDraw = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0;
    static inline unsigned resyncFrame = 0xFFFFFFFF;
    static inline std::unordered_set<CPhysical*> done;
    static inline bool seenObj = false, seenVeh = false, seenPed = false;
    static inline int coronaLogged = 0;

    static inline CVector scriptPos, prevScriptPos;
    static inline bool haveScript = false, havePrevScript = false;
    static inline CVector curRenderPos, prevRenderPos;
    static inline bool haveCurRender = false, havePrevRender = false;
    static inline std::unordered_map<unsigned, CVector> coronaPrev;

    struct Basis { CVector r, u, a, p; };

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list a; va_start(a, fmt);
        vfprintf(logFile, fmt, a);
        va_end(a);
        fflush(logFile);
    }

    static float Mag(const CVector& v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }
    static float Dot(const CVector& a, const CVector& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

    // ---------- vehicle occupant follow (unchanged, works) ----------
    static bool Capture(CPhysical* e, Basis& b) {
        if (!e || !e->m_matrix) return false;
        b.r = e->m_matrix->right;
        b.u = e->m_matrix->up;
        b.a = e->m_matrix->at;
        b.p = e->m_matrix->pos;
        return true;
    }

    static CVector Rebase(const CVector& v, const Basis& o, const Basis& n) {
        float x = Dot(v, o.r), y = Dot(v, o.u), z = Dot(v, o.a);
        return CVector(n.r.x * x + n.u.x * y + n.a.x * z,
                       n.r.y * x + n.u.y * y + n.a.y * z,
                       n.r.z * x + n.u.z * y + n.a.z * z);
    }

    static void MoveOccupant(CPed* p, const Basis& o, const Basis& n) {
        if (!p || !p->m_matrix || !p->m_pRwObject) return;
        CVector rel = p->m_matrix->pos - o.p;
        CVector r = Rebase(p->m_matrix->right, o, n);
        CVector u = Rebase(p->m_matrix->up, o, n);
        CVector a = Rebase(p->m_matrix->at, o, n);
        CVector np = n.p + Rebase(rel, o, n);
        p->m_matrix->right = r;
        p->m_matrix->up = u;
        p->m_matrix->at = a;
        p->m_matrix->pos = np;
        p->UpdateRwMatrix();
        p->UpdateRwFrame();
        p->UpdateRpHAnim();
        stats.occupantsMoved++;
    }

    static void MoveOccupants(CVehicle* v, const Basis& o, const Basis& n) {
        MoveOccupant(v->m_pDriver, o, n);
        for (int i = 0; i < 8; ++i) MoveOccupant(v->m_apPassengers[i], o, n);
    }

    // ---------- held-root handling ----------
    template <class T>
    static void Translate(T* e, const CVector& d) {
        if (e->m_matrix) {
            e->m_matrix->pos.x += d.x;
            e->m_matrix->pos.y += d.y;
            e->m_matrix->pos.z += d.z;
            return;
        }
        CVector np = e->GetPosition();
        np.x += d.x; np.y += d.y; np.z += d.z;
        if constexpr (requires { e->SetPosn(np); }) e->SetPosn(np);
    }

    // An unattached object that sits next to the player's PREVIOUS position, not the current one,
    // is a hold-task root (070A) that has not been moved with the player this frame.
    static bool IsLaggingHeldRoot(CPhysical* t) {
        if (!havePrevRender || !haveCurRender) return false;
        if (t->m_pAttachedTo || t->m_nType != ENTITY_TYPE_OBJECT) return false;
        CVector pos = t->GetPosition();
        float dPrev = Mag(pos - prevRenderPos);
        float dNow  = Mag(pos - curRenderPos);
        return dPrev < kHeldRootRadius && dPrev <= dNow;
    }

    static void ResyncChain(CPhysical* e) {
        CPhysical* chain[kMaxDepth];
        int n = 0;
        for (CPhysical* cur = e; cur && n < kMaxDepth; ) {
            chain[n++] = cur;
            CPhysical* parent = cur->m_pAttachedTo;
            if (!parent) break;
            cur = parent;
        }
        CPhysical* top = chain[n - 1];

        // --- chain hanging off a lagging hold-task root: shift it rigidly ---
        if (!top->m_pAttachedTo && IsLaggingHeldRoot(top)) {
            CVector d = curRenderPos - prevRenderPos;
            float dm = Mag(d);
            if (dm < kMinStep || dm > kMaxStep) return;
            if (done.insert(top).second) {
                Translate(top, d);
                if (top->m_pRwObject) { top->UpdateRwMatrix(); top->UpdateRwFrame(); }
                stats.heldRoots++;
                if (dm > stats.maxShift) stats.maxShift = dm;
            }
            for (int i = n - 2; i >= 0; --i) {
                CPhysical* c = chain[i];
                if (!done.insert(c).second) continue;
                Translate(c, d);
                if (c->m_pRwObject) {
                    c->UpdateRwMatrix();
                    c->UpdateRwFrame();
                    if (c->m_nType == ENTITY_TYPE_PED) c->UpdateRpHAnim();
                }
                stats.heldChildren++;
                if (c->m_nType == ENTITY_TYPE_PED) stats.heldPeds++;
            }
            return;
        }

        // --- normal chain (e.g. grabbed vehicle on the player): re-derive from parent, top-down ---
        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo || !c->m_pRwObject) continue;
            if (c->m_nType == ENTITY_TYPE_PED) continue;   // peds are only touched via held roots
            if (!done.insert(c).second) continue;

            Basis oldB{};
            bool haveOld = false;
            if (kFixOccupants && c->m_nType == ENTITY_TYPE_VEHICLE)
                haveOld = Capture(c, oldB);

            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            c->UpdateRwMatrix();
            c->UpdateRwFrame();
            float len = Mag(c->GetPosition() - before);
            stats.resynced++;
            if (len > 0.001f) stats.moved++;
            if (len > stats.maxMoved) stats.maxMoved = len;

            if (haveOld && len > 0.0001f) {
                Basis newB{};
                if (Capture(c, newB)) MoveOccupants(static_cast<CVehicle*>(c), oldB, newB);
            }
        }
    }

    static void ResyncAll() {
        done.clear();
        if (auto* pool = CPools::ms_pObjectPool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (!o || !o->m_pAttachedTo) continue;
                stats.objsAttached++;
                if (!seenObj) {
                    seenObj = true;
                    Log("first attached object: parent type %d, has RW object %d\n",
                        (int)o->m_pAttachedTo->m_nType, o->m_pRwObject ? 1 : 0);
                }
                ResyncChain(o);
            }
        }
        if (auto* pool = CPools::ms_pVehiclePool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (!v || !v->m_pAttachedTo) continue;
                stats.vehsAttached++;
                if (!seenVeh) {
                    seenVeh = true;
                    Log("first attached vehicle: parent type %d\n", (int)v->m_pAttachedTo->m_nType);
                }
                ResyncChain(v);
            }
        }
        if (auto* pool = CPools::ms_pPedPool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CPed* p = pool->GetAt(i);
                if (!p || !p->m_pAttachedTo) continue;
                stats.pedsAttached++;
                if (!seenPed) {
                    seenPed = true;
                    Log("first attached ped: parent type %d, has RW object %d\n",
                        (int)p->m_pAttachedTo->m_nType, p->m_pRwObject ? 1 : 0);
                }
                ResyncChain(p);
            }
        }
    }

    // ---------- coronas: motion-based detection ----------
    static void OnScripts() {
        stats.evScripts++;
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p) { haveScript = false; return; }
        if (haveScript) { prevScriptPos = scriptPos; havePrevScript = true; }
        scriptPos = p->GetPosition();
        haveScript = true;
    }

    // A script corona is derived from the player's position AT SCRIPT TIME, so between frames it
    // moves exactly like the script-time player position does. World-fixed coronas do not.
    // Such coronas are drawn one player-step late; shift them by (render pos - script pos).
    static void ApplyCoronaShift() {
        if (!CCoronas::aCoronas) return;
        const bool canTest = haveScript && havePrevScript && haveCurRender;
        CVector dS(0.0f, 0.0f, 0.0f), shift(0.0f, 0.0f, 0.0f);
        float dSm = 0.0f, shiftM = 0.0f;
        if (canTest) {
            dS = scriptPos - prevScriptPos;
            dSm = Mag(dS);
            shift = curRenderPos - scriptPos;
            shiftM = Mag(shift);
        }
        std::unordered_map<unsigned, CVector> now;
        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = CCoronas::aCoronas[i];
            if (!c.m_dwId) continue;
            stats.coronaRaw++;
            now[c.m_dwId] = c.m_vPosn;   // pre-shift position, for next frame's comparison
            if (c.m_bAttached || !canTest) continue;
            auto it = coronaPrev.find(c.m_dwId);
            if (it == coronaPrev.end()) continue;
            if (dSm < kMinStep || dSm > kMaxStep || shiftM > kMaxStep) continue;
            CVector dc = c.m_vPosn - it->second;
            float err = Mag(dc - dS);
            if (err > kCoronaTolAbs + kCoronaTolRel * dSm) continue;
            stats.coronaBound++;
            if (coronaLogged < 6) {
                coronaLogged++;
                Log("player-bound corona: id %u, motion error %.4f, shift %.3f\n", c.m_dwId, err, shiftM);
            }
            c.m_vPosn.x += shift.x; c.m_vPosn.y += shift.y; c.m_vPosn.z += shift.z;
            stats.coronaShifted++;
        }
        coronaPrev.swap(now);
    }

    static void OnFirstRender() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (resyncFrame == f) return;
        resyncFrame = f;
        stats.triggers++;

        CPlayerPed* p = FindPlayerPed(-1);
        if (p) {
            if (haveCurRender) { prevRenderPos = curRenderPos; havePrevRender = true; }
            curRenderPos = p->GetPosition();
            haveCurRender = true;
        }
        ResyncAll();
        ApplyCoronaShift();
    }

    static void OnDraw() {
        stats.evDraw++;
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        Log("frame %u | passes %u | attached objs %u vehs %u peds %u | chain resynced %u moved %u max %.4f | HELD roots %u children %u peds %u maxShift %.3f | occupants %u | coronas raw %u bound %u shifted %u\n",
            f, stats.triggers, stats.objsAttached, stats.vehsAttached, stats.pedsAttached,
            stats.resynced, stats.moved, stats.maxMoved,
            stats.heldRoots, stats.heldChildren, stats.heldPeds, stats.maxShift,
            stats.occupantsMoved, stats.coronaRaw, stats.coronaBound, stats.coronaShifted);
        stats = Stats();
    }

public:
    AttachSync() {
        char path[MAX_PATH] = {};
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&AttachSync::OnScripts, &self);
        if (GetModuleFileNameA(self, path, MAX_PATH)) {
            char* slash = strrchr(path, '\\');
            if (slash) { slash[1] = 0; strcat_s(path, "AttachSync.log"); }
            else strcpy_s(path, "AttachSync.log");
        } else {
            strcpy_s(path, "AttachSync.log");
        }
        logFile = fopen(path, "w");
        Log("AttachSync v6 loaded (held-root rigid shift, motion-based corona compensation)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed*)     { OnFirstRender(); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); coronaPrev.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
