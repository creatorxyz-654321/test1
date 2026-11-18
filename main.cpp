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
#include <vector>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cmath>

using namespace plugin;

class AttachSync {
    static constexpr int   kMaxDepth        = 8;
    static constexpr int   kMaxCoronas      = 64;
    static constexpr bool  kFixAttachedPeds = true;   // only peds whose parent is an object (grabbed ped)
    static constexpr bool  kFixOccupants    = true;
    static constexpr float kBoundTol        = 0.02f;

    struct Stats {
        unsigned triggers = 0, resynced = 0, moved = 0;
        float maxMoved = 0.0f;
        unsigned pedResynced = 0, pedMoved = 0; float pedMax = 0.0f;
        unsigned occupantsMoved = 0, pedsAttached = 0, objsAttached = 0, vehsAttached = 0;
        unsigned skipNoRw = 0;
        unsigned coronaRaw = 0, coronaCands = 0, coronaShifted = 0;
        unsigned evGame = 0, evScripts = 0, evDraw = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0;
    static inline unsigned resyncFrame = 0xFFFFFFFF;
    static inline std::unordered_set<CPhysical*> done;
    static inline bool seenObj = false, seenVeh = false, seenPed = false;
    static inline int coronaLogged = 0;

    struct Cand { int idx; unsigned id; };
    static inline std::vector<Cand> cands;
    static inline std::unordered_map<unsigned, float> prevLen;
    static inline CVector scriptPlayerPos;
    static inline bool scriptHave = false;

    struct Basis { CVector r, u, a, p; };

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list a; va_start(a, fmt);
        vfprintf(logFile, fmt, a);
        va_end(a);
        fflush(logFile);
    }

    static float Dot(const CVector& a, const CVector& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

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

    static void ResyncChain(CPhysical* e) {
        CPhysical* chain[kMaxDepth];
        int n = 0;
        for (CPhysical* cur = e; cur && n < kMaxDepth; ) {
            chain[n++] = cur;
            CPhysical* parent = cur->m_pAttachedTo;
            if (!parent) break;
            cur = parent;
        }
        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo) continue;
            if (!c->m_pRwObject) { stats.skipNoRw++; continue; }
            const bool isPed = (c->m_nType == ENTITY_TYPE_PED);
            if (isPed && (!kFixAttachedPeds || c->m_pAttachedTo->m_nType != ENTITY_TYPE_OBJECT)) continue;
            if (!done.insert(c).second) continue;

            Basis oldB{};
            bool haveOld = false;
            if (kFixOccupants && c->m_nType == ENTITY_TYPE_VEHICLE)
                haveOld = Capture(c, oldB);

            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            c->UpdateRwMatrix();
            c->UpdateRwFrame();
            if (isPed) c->UpdateRpHAnim();   // rebuild skeleton from the corrected frame
            float len = (c->GetPosition() - before).Magnitude();

            if (isPed) {
                stats.pedResynced++;
                if (len > 0.001f) stats.pedMoved++;
                if (len > stats.pedMax) stats.pedMax = len;
            } else {
                stats.resynced++;
                if (len > 0.001f) stats.moved++;
                if (len > stats.maxMoved) stats.maxMoved = len;
            }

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

    static void EnsureFrameResync() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (resyncFrame == f) return;
        resyncFrame = f;
        stats.triggers++;
        ResyncAll();
    }

    static void OnScripts() {
        stats.evScripts++;
        cands.clear();
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p) { scriptHave = false; return; }
        scriptPlayerPos = p->GetPosition();
        scriptHave = true;
        if (!CCoronas::aCoronas) return;

        std::unordered_map<unsigned, float> cur;
        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = CCoronas::aCoronas[i];
            if (!c.m_dwId || !c.m_bRegisteredThisFrame) continue;
            float len = (c.m_vPosn - scriptPlayerPos).Magnitude();
            stats.coronaRaw++;
            if (coronaLogged < 6) {
                coronaLogged++;
                Log("corona sighting: id %u attached %d dist-to-player %.3f\n", c.m_dwId, (int)c.m_bAttached, len);
            }
            if (c.m_bAttached) continue;
            cur[c.m_dwId] = len;
            auto it = prevLen.find(c.m_dwId);
            if (it != prevLen.end() && fabsf(len - it->second) < kBoundTol)
                cands.push_back({ i, c.m_dwId });
        }
        prevLen.swap(cur);
        stats.coronaCands += (unsigned)cands.size();
    }

    static void ApplyCoronaShift() {
        if (!scriptHave || cands.empty() || !CCoronas::aCoronas) return;
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p) return;
        CVector now = p->GetPosition();
        float dx = now.x - scriptPlayerPos.x;
        float dy = now.y - scriptPlayerPos.y;
        float dz = now.z - scriptPlayerPos.z;
        for (const Cand& c : cands) {
            CRegisteredCorona& r = CCoronas::aCoronas[c.idx];
            if (r.m_dwId != c.id) continue;
            r.m_vPosn.x += dx; r.m_vPosn.y += dy; r.m_vPosn.z += dz;
            stats.coronaShifted++;
        }
        cands.clear();
    }

    static void OnFirstRender() {
        unsigned before = stats.triggers;
        EnsureFrameResync();
        if (stats.triggers != before) ApplyCoronaShift();
    }

    static void OnDraw() {
        stats.evDraw++;
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        Log("frame %u | scripts %u draw %u | seen attached: objs %u vehs %u peds %u | OBJ/VEH resynced %u moved %u max %.4f | PED resynced %u moved %u max %.4f | skipped(no RW) %u | occupants moved %u | coronas raw %u bound %u shifted %u\n",
            f, stats.evScripts, stats.evDraw,
            stats.objsAttached, stats.vehsAttached, stats.pedsAttached,
            stats.resynced, stats.moved, stats.maxMoved,
            stats.pedResynced, stats.pedMoved, stats.pedMax,
            stats.skipNoRw, stats.occupantsMoved,
            stats.coronaRaw, stats.coronaCands, stats.coronaShifted);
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
        Log("AttachSync v5 loaded (pool resync, occupants, grabbed-ped resync, corona diagnostics)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed*)     { OnFirstRender(); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); cands.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
