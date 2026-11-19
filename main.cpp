#include "plugin.h"
#include "common.h"
#include "CTimer.h"
#include "CWorld.h"
#include "CObject.h"
#include "CVehicle.h"
#include "CPed.h"
#include "CPlayerPed.h"
#include "CPedIntelligence.h"
#include "CTaskSimpleHoldEntity.h"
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
    static constexpr int   kMaxDepth      = 8;
    static constexpr int   kMaxCoronas    = 64;
    static constexpr float kMinStep       = 0.01f;
    static constexpr float kMaxStep       = 500.0f;
    static constexpr float kPedMaxDist    = 6.0f;     // a grabbed ped farther than this from the player counts as lost
    static constexpr float kUnchangedTol  = 0.001f;   // corona not re-registered since the script-time snapshot
    static constexpr float kBoundRatio    = 0.5f;     // corona motion must match the player's within this fraction
    static constexpr float kBoundAbs      = 0.05f;

    // AttachSync.ini (next to the .asi), section [AttachSync], reloaded every ~300 frames. All default to 1.
    static inline int  cfgGrabbedPed = 1, cfgOccupants = 1, cfgCoronas = 1;
    static inline char iniPath[MAX_PATH] = {};

    struct Stats {
        unsigned vehChains = 0, vehMoved = 0, occupants = 0; float vehMax = 0.0f;
        unsigned heldFrames = 0, pedSeen = 0, pedFixed = 0, pedReverted = 0;
        double rootDist = 0, pedPlayerPre = 0, pedPlayerPost = 0, pedObjPre = 0, pedObjPost = 0;
        float pedPostMax = 0.0f;
        double stepSum = 0; unsigned nStep = 0;
        unsigned cSum[3] = {}, cN[3] = {}, cMax[3] = {};
        unsigned cUnchanged = 0, cBound = 0, cShifted = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0, resyncFrame = 0xFFFFFFFF;
    static inline bool dumpScriptCoronas = true;
    static inline std::unordered_set<CPhysical*> done;

    static inline CVector scriptPos, prevScriptPos, curRenderPos, prevRenderPos;
    static inline bool haveScript = false, havePrevScript = false, haveCurRender = false, havePrevRender = false;
    static inline std::unordered_map<unsigned, CVector> scriptSnap, prevSnap;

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

    static void LoadCfg() {
        if (!iniPath[0]) return;
        cfgGrabbedPed = GetPrivateProfileIntA("AttachSync", "GrabbedPed", 1, iniPath);
        cfgOccupants  = GetPrivateProfileIntA("AttachSync", "VehicleOccupants", 1, iniPath);
        cfgCoronas    = GetPrivateProfileIntA("AttachSync", "Coronas", 1, iniPath);
    }

    static bool Capture(CPhysical* e, Basis& b) {
        if (!e || !e->m_matrix) return false;
        b.r = e->m_matrix->right; b.u = e->m_matrix->up;
        b.a = e->m_matrix->at;    b.p = e->m_matrix->pos;
        return true;
    }

    static void Restore(CPhysical* e, const Basis& b) {
        if (!e || !e->m_matrix) return;
        e->m_matrix->right = b.r; e->m_matrix->up = b.u;
        e->m_matrix->at = b.a;    e->m_matrix->pos = b.p;
    }

    static CVector Rebase(const CVector& v, const Basis& o, const Basis& n) {
        float x = Dot(v, o.r), y = Dot(v, o.u), z = Dot(v, o.a);
        return CVector(n.r.x * x + n.u.x * y + n.a.x * z,
                       n.r.y * x + n.u.y * y + n.a.y * z,
                       n.r.z * x + n.u.z * y + n.a.z * z);
    }

    static CPhysical* TopOf(CPhysical* e) {
        int depth = 0;
        while (e && e->m_pAttachedTo && depth++ < kMaxDepth) e = e->m_pAttachedTo;
        return e;
    }

    // ================= grabbed vehicle + occupants (confirmed working, unchanged) =================
    static void MoveOccupant(CPed* p, const Basis& o, const Basis& n) {
        if (!p || !p->m_matrix || !p->m_pRwObject) return;
        CVector rel = p->m_matrix->pos - o.p;
        CVector r = Rebase(p->m_matrix->right, o, n);
        CVector u = Rebase(p->m_matrix->up, o, n);
        CVector a = Rebase(p->m_matrix->at, o, n);
        CVector np = n.p + Rebase(rel, o, n);
        p->m_matrix->right = r; p->m_matrix->up = u; p->m_matrix->at = a; p->m_matrix->pos = np;
        p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim();
        stats.occupants++;
    }

    static void MoveOccupants(CVehicle* v, const Basis& o, const Basis& n) {
        MoveOccupant(v->m_pDriver, o, n);
        for (int i = 0; i < 8; ++i) MoveOccupant(v->m_apPassengers[i], o, n);
    }

    // Only chains that contain a vehicle are touched. Heat-vision and other object chains are never modified.
    static void ResyncVehicleChain(CVehicle* v) {
        CPhysical* chain[kMaxDepth];
        int n = 0;
        for (CPhysical* cur = v; cur && n < kMaxDepth; ) {
            chain[n++] = cur;
            CPhysical* parent = cur->m_pAttachedTo;
            if (!parent) break;
            cur = parent;
        }
        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo || !c->m_pRwObject) continue;
            if (c->m_nType == ENTITY_TYPE_PED) continue;
            if (!done.insert(c).second) continue;

            Basis oldB{};
            bool haveOld = false;
            if (cfgOccupants && c->m_nType == ENTITY_TYPE_VEHICLE) haveOld = Capture(c, oldB);

            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            c->UpdateRwMatrix();
            c->UpdateRwFrame();
            float len = Mag(c->GetPosition() - before);
            stats.vehChains++;
            if (len > 0.001f) stats.vehMoved++;
            if (len > stats.vehMax) stats.vehMax = len;

            if (haveOld && len > 0.0001f) {
                Basis newB{};
                if (Capture(c, newB)) MoveOccupants(static_cast<CVehicle*>(c), oldB, newB);
            }
        }
    }

    // ================= grabbed ped (070A hold task + 04F4 turret attach) =================
    // The held object is already correct at render time, so it is NEVER modified. The ped, which the game
    // positioned from a stale parent state, is re-derived from the object with the game's own attach formula.
    static CPhysical* FindHeldRootViaTask() {
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p || !p->m_pIntelligence) return nullptr;
        CTaskSimpleHoldEntity* t = p->m_pIntelligence->GetTaskHold(false);
        if (!t) t = p->m_pIntelligence->GetTaskHold(true);
        if (!t || !t->m_pEntityToHold) return nullptr;
        CEntity* e = t->m_pEntityToHold;
        if (e->m_nType != ENTITY_TYPE_OBJECT) return nullptr;
        return static_cast<CPhysical*>(e);
    }

    static void HandleGrabbedPeds() {
        if (!haveCurRender) return;
        CPhysical* root = FindHeldRootViaTask();
        if (!root) return;
        auto* pool = CPools::ms_pPedPool;
        if (!pool) return;

        bool any = false;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || !p->m_pAttachedTo || TopOf(p) != root) continue;
            any = true;
            stats.pedSeen++;
            stats.pedPlayerPre += Mag(p->GetPosition() - curRenderPos);
            stats.pedObjPre    += Mag(p->GetPosition() - root->GetPosition());

            Basis before{};
            const bool have = Capture(p, before);
            p->PositionAttachedEntity();
            float dPlayer = Mag(p->GetPosition() - curRenderPos);
            if (have && dPlayer > kPedMaxDist) {          // would have been lost: undo this frame's correction
                Restore(p, before);
                stats.pedReverted++;
                dPlayer = Mag(p->GetPosition() - curRenderPos);
            }
            if (p->m_pRwObject) { p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim(); }
            stats.pedFixed++;
            stats.pedPlayerPost += dPlayer;
            stats.pedObjPost    += Mag(p->GetPosition() - root->GetPosition());
            if (dPlayer > stats.pedPostMax) stats.pedPostMax = dPlayer;
        }
        if (any) {
            stats.heldFrames++;
            stats.rootDist += Mag(root->GetPosition() - curRenderPos);
        }
    }

    // ================= coronas =================
    static unsigned CoronaKey(const CRegisteredCorona& c, int i) {
        return c.m_dwId ? c.m_dwId : (0x80000000u | (unsigned)i);
    }

    // stage 0 = right after scripts, 1 = first render of the frame, 2 = draw
    static void CountCoronas(int stage) {
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr) return;
        unsigned act = 0;
        int shown = 0;
        for (int i = 0; i < kMaxCoronas; ++i) {
            const CRegisteredCorona& c = arr[i];
            if (!c.m_dwId && !c.m_bRegisteredThisFrame) continue;
            act++;
            if (stage == 0 && dumpScriptCoronas && shown < 4) {
                shown++;
                Log("  corona after scripts [%d] id %u pos %.2f %.2f %.2f regThisFrame %d attached %d\n",
                    i, c.m_dwId, c.m_vPosn.x, c.m_vPosn.y, c.m_vPosn.z,
                    (int)c.m_bRegisteredThisFrame, (int)c.m_bAttached);
            }
        }
        stats.cSum[stage] += act; stats.cN[stage]++;
        if (act > stats.cMax[stage]) stats.cMax[stage] = act;
        if (stage == 0) dumpScriptCoronas = false;
    }

    // Snapshot of every active corona right after scripts ran (positions as the scripts left them).
    static void SnapshotCoronas() {
        prevSnap.swap(scriptSnap);
        scriptSnap.clear();
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr) return;
        for (int i = 0; i < kMaxCoronas; ++i) {
            const CRegisteredCorona& c = arr[i];
            if (!c.m_dwId && !c.m_bRegisteredThisFrame) continue;
            scriptSnap[CoronaKey(c, i)] = c.m_vPosn;
        }
    }

    // Script coronas are placed from the player's script-time position, which is one step behind the final
    // position the player has at render time. Shift exactly the coronas that (a) nobody touched since the script
    // snapshot and (b) moved with the player between frames. World-fixed and engine-updated coronas are left alone.
    static void ApplyCoronaShift() {
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr || !cfgCoronas) return;
        if (!haveScript || !havePrevScript || !haveCurRender) return;
        CVector dS = scriptPos - prevScriptPos;
        CVector shift = curRenderPos - scriptPos;
        float dSm = Mag(dS), shiftM = Mag(shift);
        if (dSm < kMinStep || dSm > kMaxStep || shiftM < kMinStep || shiftM > kMaxStep) return;

        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = arr[i];
            if (!c.m_dwId && !c.m_bRegisteredThisFrame) continue;
            unsigned key = CoronaKey(c, i);
            auto snap = scriptSnap.find(key);
            if (snap == scriptSnap.end()) continue;
            if (Mag(c.m_vPosn - snap->second) > kUnchangedTol) continue;   // re-registered after scripts: already fresh
            stats.cUnchanged++;
            auto prev = prevSnap.find(key);
            if (prev == prevSnap.end()) continue;
            float err = Mag((snap->second - prev->second) - dS);
            if (err > kBoundRatio * dSm + kBoundAbs) continue;             // does not follow the player
            stats.cBound++;
            c.m_vPosn.x += shift.x; c.m_vPosn.y += shift.y; c.m_vPosn.z += shift.z;
            stats.cShifted++;
        }
    }

    // ================= frame driver =================
    static void OnScripts() {
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p) { haveScript = false; return; }
        if (haveScript) { prevScriptPos = scriptPos; havePrevScript = true; }
        scriptPos = p->GetPosition();
        haveScript = true;
        CountCoronas(0);
        SnapshotCoronas();
    }

    static void OnFirstRender() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (resyncFrame == f) return;
        resyncFrame = f;
        done.clear();

        CPlayerPed* p = FindPlayerPed(-1);
        if (p) {
            if (haveCurRender) { prevRenderPos = curRenderPos; havePrevRender = true; }
            curRenderPos = p->GetPosition();
            haveCurRender = true;
        }
        if (haveCurRender && havePrevRender) { stats.stepSum += Mag(curRenderPos - prevRenderPos); stats.nStep++; }

        if (auto* pool = CPools::ms_pVehiclePool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (v && v->m_pAttachedTo) ResyncVehicleChain(v);
            }

        if (cfgGrabbedPed) HandleGrabbedPeds();

        CountCoronas(1);
        ApplyCoronaShift();
    }

    static void OnDraw() {
        CountCoronas(2);
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        LoadCfg();
        auto avg  = [](double s, unsigned n) { return n ? s / n : 0.0; };
        auto cav  = [](unsigned s, unsigned n) { return n ? (double)s / n : 0.0; };
        Log("frame %u | cfg ped %d occ %d cor %d | avg step %.3f\n"
            "   VEHICLE chains %u moved %u max %.3f occupants %u\n"
            "   PED held frames %u seen %u fixed %u reverted %u | held object dist to player %.3f | ped->player pre %.3f post %.3f (max post %.3f) | ped->object pre %.3f post %.3f\n"
            "   CORONA active avg [after scripts %.2f, render %.2f, draw %.2f] max [%u %u %u] | untouched-since-script %u, follows player %u, shifted %u\n",
            f, cfgGrabbedPed, cfgOccupants, cfgCoronas, avg(stats.stepSum, stats.nStep),
            stats.vehChains, stats.vehMoved, stats.vehMax, stats.occupants,
            stats.heldFrames, stats.pedSeen, stats.pedFixed, stats.pedReverted,
            avg(stats.rootDist, stats.heldFrames),
            avg(stats.pedPlayerPre, stats.pedSeen), avg(stats.pedPlayerPost, stats.pedSeen), stats.pedPostMax,
            avg(stats.pedObjPre, stats.pedSeen), avg(stats.pedObjPost, stats.pedSeen),
            cav(stats.cSum[0], stats.cN[0]), cav(stats.cSum[1], stats.cN[1]), cav(stats.cSum[2], stats.cN[2]),
            stats.cMax[0], stats.cMax[1], stats.cMax[2],
            stats.cUnchanged, stats.cBound, stats.cShifted);
        stats = Stats();
        dumpScriptCoronas = true;
    }

public:
    AttachSync() {
        char path[MAX_PATH] = {};
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&AttachSync::OnScripts, &self);
        if (GetModuleFileNameA(self, path, MAX_PATH)) {
            char* slash = strrchr(path, '\\');
            if (slash) {
                slash[1] = 0;
                strcpy_s(iniPath, path);  strcat_s(iniPath, "AttachSync.ini");
                strcat_s(path, "AttachSync.log");
            } else strcpy_s(path, "AttachSync.log");
        } else strcpy_s(path, "AttachSync.log");
        logFile = fopen(path, "w");
        LoadCfg();
        Log("AttachSync v10 loaded (vehicle chains; grabbed ped derived from untouched hold object, ON by default; snapshot-based corona shift)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed*)     { OnFirstRender(); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); scriptSnap.clear(); prevSnap.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
