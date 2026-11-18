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
    static constexpr bool  kFixAttachedPeds = false;  // experimental
    static constexpr bool  kFixOccupants    = true;   // move driver/passengers with a corrected vehicle
    static constexpr float kBoundTol        = 0.02f;

    struct Stats {
        unsigned earlyResynced = 0, earlyMoved = 0;
        unsigned lateResynced = 0, lateMoved = 0;
        float earlyMax = 0.0f, lateMax = 0.0f;
        unsigned pedsAttached = 0, occupantsMoved = 0;
        unsigned coronaCands = 0, coronaShifted = 0;
        unsigned evGame = 0, evScripts = 0, evDraw = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0;
    static inline unsigned lateFrame = 0xFFFFFFFF;
    static inline std::unordered_set<CPhysical*> earlySet, lateSet;
    static inline bool seenObj = false, seenVeh = false, seenPed = false;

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

    // Express direction v (given in world space) in basis o, rebuild it in basis n.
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
        stats.occupantsMoved++;
    }

    static void MoveOccupants(CVehicle* v, const Basis& o, const Basis& n) {
        MoveOccupant(v->m_pDriver, o, n);
        for (int i = 0; i < 8; ++i) MoveOccupant(v->m_apPassengers[i], o, n);
    }

    static void ResyncChain(CPhysical* e, std::unordered_set<CPhysical*>& seen,
                            unsigned& count, unsigned& over, float& maxMoved, bool moveOccupants) {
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
            if (!c->m_pAttachedTo || !c->m_pRwObject) continue;
            if (c->m_nType == ENTITY_TYPE_PED && !kFixAttachedPeds) continue;
            if (!seen.insert(c).second) continue;

            Basis oldB{};
            bool haveOld = false;
            if (moveOccupants && kFixOccupants && c->m_nType == ENTITY_TYPE_VEHICLE)
                haveOld = Capture(c, oldB);

            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            c->UpdateRwMatrix();   // game matrix -> RW frame
            c->UpdateRwFrame();
            float len = (c->GetPosition() - before).Magnitude();
            count++;
            if (len > 0.001f) over++;
            if (len > maxMoved) maxMoved = len;

            if (haveOld && len > 0.0001f) {
                Basis newB{};
                if (Capture(c, newB)) MoveOccupants(static_cast<CVehicle*>(c), oldB, newB);
            }
        }
    }

    static void ResyncAll() {
        earlySet.clear();
        if (auto* pool = CPools::ms_pObjectPool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (!o || !o->m_pAttachedTo) continue;
                if (!seenObj) {
                    seenObj = true;
                    Log("first attached object (early pass): parent type %d\n", (int)o->m_pAttachedTo->m_nType);
                }
                ResyncChain(o, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax, true);
            }
        }
        if (auto* pool = CPools::ms_pVehiclePool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (!v || !v->m_pAttachedTo) continue;
                if (!seenVeh) {
                    seenVeh = true;
                    Log("first attached vehicle (early pass): parent type %d\n", (int)v->m_pAttachedTo->m_nType);
                }
                ResyncChain(v, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax, true);
            }
        }
        if (auto* pool = CPools::ms_pPedPool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CPed* p = pool->GetAt(i);
                if (!p || !p->m_pAttachedTo) continue;
                stats.pedsAttached++;
                if (!seenPed) {
                    seenPed = true;
                    Log("first attached ped (early pass): parent type %d\n", (int)p->m_pAttachedTo->m_nType);
                }
                if (kFixAttachedPeds)
                    ResyncChain(p, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax, false);
            }
        }
    }

    static void OnRender(CPhysical* e) {
        if (!e || !e->m_pAttachedTo) return;
        if (lateFrame != (unsigned)CTimer::m_FrameCounter) {
            lateSet.clear();
            lateFrame = (unsigned)CTimer::m_FrameCounter;
        }
        ResyncChain(e, lateSet, stats.lateResynced, stats.lateMoved, stats.lateMax, true);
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
            if (!c.m_dwId || !c.m_bRegisteredThisFrame || c.m_bAttached) continue;
            float len = (c.m_vPosn - scriptPlayerPos).Magnitude();
            cur[c.m_dwId] = len;
            auto it = prevLen.find(c.m_dwId);
            if (it != prevLen.end() && fabsf(len - it->second) < kBoundTol)
                cands.push_back({ i, c.m_dwId });
        }
        prevLen.swap(cur);
        stats.coronaCands += (unsigned)cands.size();
    }

    static void OnGameProcess() {
        stats.evGame++;
        ResyncAll();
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

    static void OnDraw() {
        stats.evDraw++;
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        Log("frame %u | events game %u scripts %u draw %u | EARLY resynced %u moved %u max %.4f | LATE resynced %u moved %u max %.4f | occupants moved %u | attached peds %u | coronas bound %u shifted %u\n",
            f, stats.evGame, stats.evScripts, stats.evDraw,
            stats.earlyResynced, stats.earlyMoved, stats.earlyMax,
            stats.lateResynced, stats.lateMoved, stats.lateMax,
            stats.occupantsMoved, stats.pedsAttached,
            stats.coronaCands, stats.coronaShifted);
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
        Log("AttachSync v3 loaded (pool resync, RW sync, occupant follow, corona compensation, event counters)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::gameProcessEvent    += [] { OnGameProcess(); };
        Events::objectRenderEvent   += [](CObject* o)  { OnRender(o); };
        Events::vehicleRenderEvent  += [](CVehicle* v) { OnRender(v); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            earlySet.clear(); lateSet.clear(); cands.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
