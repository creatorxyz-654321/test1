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
    static constexpr float kPedMaxDist    = 6.0f;      // a grabbed ped farther than this from the player counts as lost
    static constexpr float kCalmPos       = 0.02f;     // hold object counts as "still" below this per-frame move
    static constexpr float kCalmDot       = 0.99995f;  // ...and below this per-frame axis change
    static constexpr int   kStableFrames  = 12;        // engine pose must be identical this many frames before it is learned
    static constexpr float kStablePos     = 0.01f;
    static constexpr float kStableDot     = 0.9999f;
    static constexpr float kMaxOffset     = 3.0f;      // ignore learned offsets larger than this
    static constexpr int   kRootGrace     = 120;       // frames the last held object is remembered if the hold task is not found
    static constexpr int   kTrackGrace    = 120;       // frames a ped's learned pose is remembered after it disappears
    static constexpr float kUnchangedTol  = 0.001f;
    static constexpr float kBoundRatio    = 0.5f;
    static constexpr float kBoundAbs      = 0.05f;

    // AttachSync.ini (next to the .asi), section [AttachSync], reloaded every ~300 frames. All default to 1.
    static inline int  cfgGrabbedPed = 1, cfgOccupants = 1, cfgCoronas = 1, cfgGlobalPose = 1;
    static inline char iniPath[MAX_PATH] = {};

    struct Basis { CVector r, u, a, p; };
    struct Pose  { bool valid = false; CVector pos, r, u, a; };
    struct Track { CPhysical* parent = nullptr; Pose cand, learned; int stable = 0; int missing = 0; };

    struct Stats {
        unsigned vehChains = 0, vehMoved = 0, occupants = 0; float vehMax = 0.0f;
        unsigned heldFrames = 0, pedSeen = 0, pedRebuilt = 0, pedGlobal = 0, pedReverted = 0, pedLearned = 0;
        unsigned pedNoPose = 0, pedCalmSkip = 0, rootFromCache = 0;
        unsigned heldRendered = 0, heldCulled = 0, evGame = 0;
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

    // grabbed-ped state
    static inline std::unordered_map<CPed*, Track> tracks;
    static inline Pose globalPose;
    static inline CPhysical* cachedRoot = nullptr;
    static inline int rootMissing = 0;
    static inline CPhysical* prevObjRoot = nullptr;
    static inline Basis prevObj;
    static inline bool havePrevObj = false;
    static inline std::unordered_set<CPed*> heldNow, heldLast, renderedNow, renderedLast;
    static inline bool haveLearnedLog = false;
    static inline CVector learnedLog;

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
        cfgGlobalPose = GetPrivateProfileIntA("AttachSync", "GlobalPoseFallback", 1, iniPath);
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

    static CVector ToLocal(const Basis& o, const CVector& v) {
        return CVector(Dot(v, o.r), Dot(v, o.u), Dot(v, o.a));
    }

    static CVector FromLocal(const Basis& o, const CVector& c) {
        return CVector(o.r.x * c.x + o.u.x * c.y + o.a.x * c.z,
                       o.r.y * c.x + o.u.y * c.y + o.a.y * c.z,
                       o.r.z * c.x + o.u.z * c.y + o.a.z * c.z);
    }

    static CVector Rebase(const CVector& v, const Basis& o, const Basis& n) { return FromLocal(n, ToLocal(o, v)); }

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

    static Pose Measure(const Basis& ob, const Basis& pb) {
        Pose m;
        m.valid = true;
        m.pos = ToLocal(ob, pb.p - ob.p);
        m.r = ToLocal(ob, pb.r); m.u = ToLocal(ob, pb.u); m.a = ToLocal(ob, pb.a);
        return m;
    }

    static bool Similar(const Pose& a, const Pose& b) {
        return a.valid && b.valid && Mag(a.pos - b.pos) < kStablePos &&
               Dot(a.r, b.r) > kStableDot && Dot(a.u, b.u) > kStableDot && Dot(a.a, b.a) > kStableDot;
    }

    static void AgeTracks() {
        for (auto it = tracks.begin(); it != tracks.end(); ) {
            if (heldNow.count(it->first)) { ++it; continue; }
            if (++it->second.missing > kTrackGrace) it = tracks.erase(it); else ++it;
        }
    }

    // The hold object is already correct at render time and is never modified. The ped's pose relative to the
    // object (your turret offset + facing) is learned when the engine's placement is exact (object still, pose
    // identical for kStableFrames frames) and is kept. While flying, the ped is rebuilt from that pose and the
    // object's current matrix, so offsets are preserved.
    static void HandleGrabbedPeds() {
        heldNow.clear();
        if (!haveCurRender) return;
        auto* pool = CPools::ms_pPedPool;
        if (!pool) return;

        CPhysical* taskRoot = FindHeldRootViaTask();
        if (taskRoot) { cachedRoot = taskRoot; rootMissing = 0; }
        else if (cachedRoot && ++rootMissing > kRootGrace) { cachedRoot = nullptr; rootMissing = 0; }
        CPhysical* root = cachedRoot;
        if (!root) { havePrevObj = false; return; }

        bool haveOb = false, objCalm = false, any = false;
        Basis ob{};

        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || !p->m_pAttachedTo || TopOf(p) != root) continue;

            if (!haveOb) {                                   // first matching ped: read the object (only now)
                if (!Capture(root, ob)) break;
                haveOb = true;
                if (!taskRoot) stats.rootFromCache++;
                if (havePrevObj && prevObjRoot == root) {
                    objCalm = Mag(ob.p - prevObj.p) < kCalmPos &&
                              Dot(ob.r, prevObj.r) > kCalmDot && Dot(ob.u, prevObj.u) > kCalmDot && Dot(ob.a, prevObj.a) > kCalmDot;
                }
                prevObj = ob; prevObjRoot = root; havePrevObj = true;
            }

            Basis pb{};
            if (!Capture(p, pb)) continue;
            any = true;
            heldNow.insert(p);
            stats.pedSeen++;
            const float dObj = Mag(pb.p - ob.p);
            const float dPlayerPre = Mag(pb.p - curRenderPos);
            stats.pedObjPre += dObj;
            stats.pedPlayerPre += dPlayerPre;

            Track& t = tracks[p];
            if (t.parent != p->m_pAttachedTo) { t = Track(); t.parent = p->m_pAttachedTo; }   // new attachment: forget old pose
            t.missing = 0;

            // measure the engine's own placement (independent of our edits: the engine re-derives it every frame)
            Pose m = Measure(ob, pb);
            if (Similar(m, t.cand)) t.stable++; else t.stable = 0;
            t.cand = m;
            if (objCalm && t.stable >= kStableFrames && Mag(m.pos) < kMaxOffset) {
                t.learned = m;
                globalPose = m;
                stats.pedLearned++;
                learnedLog = m.pos; haveLearnedLog = true;
            }

            if (objCalm) {                                   // engine placement is exact while the object is still
                stats.pedCalmSkip++;
                stats.pedPlayerPost += dPlayerPre;
                stats.pedObjPost += dObj;
                continue;
            }

            const Pose* use = t.learned.valid ? &t.learned : ((cfgGlobalPose && globalPose.valid) ? &globalPose : nullptr);
            if (!use) {                                      // nothing learned yet: leave the engine's pose alone
                stats.pedNoPose++;
                stats.pedPlayerPost += dPlayerPre;
                stats.pedObjPost += dObj;
                continue;
            }
            if (use == &globalPose) stats.pedGlobal++;

            p->m_matrix->right = FromLocal(ob, use->r);
            p->m_matrix->up    = FromLocal(ob, use->u);
            p->m_matrix->at    = FromLocal(ob, use->a);
            CVector off = FromLocal(ob, use->pos);
            p->m_matrix->pos = CVector(ob.p.x + off.x, ob.p.y + off.y, ob.p.z + off.z);

            float dPlayer = Mag(p->GetPosition() - curRenderPos);
            if (dPlayer > kPedMaxDist) {                     // would have been lost: undo this frame
                Restore(p, pb);
                stats.pedReverted++;
                dPlayer = Mag(p->GetPosition() - curRenderPos);
            } else {
                stats.pedRebuilt++;
            }
            if (p->m_pRwObject) { p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim(); }
            stats.pedPlayerPost += dPlayer;
            stats.pedObjPost += Mag(p->GetPosition() - ob.p);
            if (dPlayer > stats.pedPostMax) stats.pedPostMax = dPlayer;
        }
        if (!haveOb) havePrevObj = false;
        if (any) {
            stats.heldFrames++;
            stats.rootDist += Mag(ob.p - curRenderPos);
        }
    }

    // ================= coronas (unchanged) =================
    static unsigned CoronaKey(const CRegisteredCorona& c, int i) {
        return c.m_dwId ? c.m_dwId : (0x80000000u | (unsigned)i);
    }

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
            if (Mag(c.m_vPosn - snap->second) > kUnchangedTol) continue;
            stats.cUnchanged++;
            auto prev = prevSnap.find(key);
            if (prev == prevSnap.end()) continue;
            float err = Mag((snap->second - prev->second) - dS);
            if (err > kBoundRatio * dSm + kBoundAbs) continue;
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

        // was every ped that was held last frame actually drawn last frame? (tests the culling theory)
        renderedLast.swap(renderedNow);
        renderedNow.clear();
        for (CPed* p : heldLast) {
            if (renderedLast.count(p)) stats.heldRendered++; else stats.heldCulled++;
        }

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

        if (cfgGrabbedPed) HandleGrabbedPeds(); else { heldNow.clear(); tracks.clear(); }
        AgeTracks();
        heldLast = heldNow;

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
        Log("frame %u | cfg ped %d occ %d cor %d global %d | avg step %.3f | events game %u\n"
            "   VEHICLE chains %u moved %u max %.3f occupants %u\n"
            "   PED held frames %u seen %u rebuilt %u (global pose %u) reverted %u learned %u noPose %u calm %u | root from cache %u | held object->player %.3f | ped->player pre %.3f post %.3f (max post %.3f) | ped->object pre %.3f post %.3f\n"
            "   PED drawn %u, NOT drawn %u (held peds that never reached the render stage) | learned local offset %.3f %.3f %.3f\n"
            "   CORONA active avg [after scripts %.2f, render %.2f, draw %.2f] max [%u %u %u] | untouched-since-script %u, follows player %u, shifted %u\n",
            f, cfgGrabbedPed, cfgOccupants, cfgCoronas, cfgGlobalPose, avg(stats.stepSum, stats.nStep), stats.evGame,
            stats.vehChains, stats.vehMoved, stats.vehMax, stats.occupants,
            stats.heldFrames, stats.pedSeen, stats.pedRebuilt, stats.pedGlobal, stats.pedReverted, stats.pedLearned,
            stats.pedNoPose, stats.pedCalmSkip, stats.rootFromCache,
            avg(stats.rootDist, stats.heldFrames),
            avg(stats.pedPlayerPre, stats.pedSeen), avg(stats.pedPlayerPost, stats.pedSeen), stats.pedPostMax,
            avg(stats.pedObjPre, stats.pedSeen), avg(stats.pedObjPost, stats.pedSeen),
            stats.heldRendered, stats.heldCulled,
            haveLearnedLog ? learnedLog.x : 0.0f, haveLearnedLog ? learnedLog.y : 0.0f, haveLearnedLog ? learnedLog.z : 0.0f,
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
        Log("AttachSync v12 loaded (persistent grabbed-ped pose, stability-based learning, global fallback; draw/cull counters)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::gameProcessEvent    += [] { stats.evGame++; };      // counter only: tells us whether this hook ever fires here
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed* p)   { OnFirstRender(); renderedNow.insert(p); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); scriptSnap.clear(); prevSnap.clear();
            tracks.clear(); heldNow.clear(); heldLast.clear(); renderedNow.clear(); renderedLast.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
