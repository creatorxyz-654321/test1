#include "plugin.h"
#include "common.h"
#include "CTimer.h"
#include "CWorld.h"
#include "CObject.h"
#include "CVehicle.h"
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
    static constexpr bool  kFixAttachedPeds = false;  // experimental, see notes
    static constexpr float kBoundTol        = 0.02f;  // corona "follows player" distance tolerance

    struct Stats {
        unsigned earlyResynced = 0, earlyMoved = 0;
        unsigned lateResynced = 0, lateMoved = 0;
        float earlyMax = 0.0f, lateMax = 0.0f;
        unsigned pedsAttached = 0;
        unsigned coronaCands = 0, coronaShifted = 0;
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

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list a; va_start(a, fmt);
        vfprintf(logFile, fmt, a);
        va_end(a);
        fflush(logFile);
    }

    // Re-position one attachment chain top-down (root first), once per set.
    static void ResyncChain(CPhysical* e, std::unordered_set<CPhysical*>& seen,
                            unsigned& count, unsigned& over, float& maxMoved) {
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
            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            c->UpdateRwMatrix();   // game matrix -> RW frame
            c->UpdateRwFrame();
            float len = (c->GetPosition() - before).Magnitude();
            count++;
            if (len > 0.001f) over++;
            if (len > maxMoved) maxMoved = len;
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
                    Log("first attached object: parent type %d, offset %.3f %.3f %.3f\n",
                        (int)o->m_pAttachedTo->m_nType,
                        o->m_vecAttachOffset.x, o->m_vecAttachOffset.y, o->m_vecAttachOffset.z);
                }
                ResyncChain(o, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax);
            }
        }
        if (auto* pool = CPools::ms_pVehiclePool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (!v || !v->m_pAttachedTo) continue;
                if (!seenVeh) {
                    seenVeh = true;
                    Log("first attached vehicle: parent type %d, offset %.3f %.3f %.3f\n",
                        (int)v->m_pAttachedTo->m_nType,
                        v->m_vecAttachOffset.x, v->m_vecAttachOffset.y, v->m_vecAttachOffset.z);
                }
                ResyncChain(v, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax);
            }
        }
        if (auto* pool = CPools::ms_pPedPool) {
            for (int i = 0; i < pool->m_nSize; ++i) {
                CPed* p = pool->GetAt(i);
                if (!p || !p->m_pAttachedTo) continue;
                stats.pedsAttached++;
                if (!seenPed) {
                    seenPed = true;
                    Log("first attached ped: parent type %d, offset %.3f %.3f %.3f\n",
                        (int)p->m_pAttachedTo->m_nType,
                        p->m_vecAttachOffset.x, p->m_vecAttachOffset.y, p->m_vecAttachOffset.z);
                }
                if (kFixAttachedPeds)
                    ResyncChain(p, earlySet, stats.earlyResynced, stats.earlyMoved, stats.earlyMax);
            }
        }
    }

    // Late (render-time) pass: only a check/safety net after the early pass.
    static void OnRender(CPhysical* e) {
        if (!e || !e->m_pAttachedTo) return;
        if (lateFrame != (unsigned)CTimer::m_FrameCounter) {
            lateSet.clear();
            lateFrame = (unsigned)CTimer::m_FrameCounter;
        }
        ResyncChain(e, lateSet, stats.lateResynced, stats.lateMoved, stats.lateMax);
    }

    // Right after scripts: find coronas that follow the player at a fixed offset.
    static void OnScripts() {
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

    // After the world update: the player has moved, so fix attachments and
    // shift player-bound script coronas by the exact displacement.
    static void OnGameProcess() {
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
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        Log("frame %u | EARLY resynced %u moved %u max %.4f | LATE resynced %u moved %u max %.4f | attached peds %u | coronas bound %u shifted %u\n",
            f, stats.earlyResynced, stats.earlyMoved, stats.earlyMax,
            stats.lateResynced, stats.lateMoved, stats.lateMax,
            stats.pedsAttached, stats.coronaCands, stats.coronaShifted);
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
        Log("AttachSync v2 loaded (early pool resync + RW matrix/frame sync + corona compensation)\n");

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
