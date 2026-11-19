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
#include <unordered_set>
#include <unordered_map>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cstdint>
#include <cmath>

using namespace plugin;

// ======================= script-slot hook (runs where the script engine now executes) =======================
// Non-static on purpose: these are referenced from the naked function's inline asm.
uintptr_t       gScriptProc = 0;     // the script-engine function that used to be called at 0x53BFC7
uintptr_t       gOrigCall   = 0;     // the call that originally sat at the new site (0x53C131); we jump to it afterwards
volatile unsigned gHookCount = 0;
CVector         gProbePos;
volatile bool   gProbeHave = false;

void __cdecl AttachSyncProbe() {
    CPlayerPed* p = FindPlayerPed(-1);
    if (p) { gProbePos = p->GetPosition(); gProbeHave = true; }
}

// Replaces the original `call X` at the new site. Registers/flags are preserved around our work,
// then we tail-jump to X so it sees exactly the stack and registers the original call would have given it.
__declspec(naked) void AttachSyncScriptSlot() {
    __asm {
        pushfd
        pushad
        inc dword ptr [gHookCount]
        call AttachSyncProbe
        call dword ptr [gScriptProc]
        popad
        popfd
        jmp dword ptr [gOrigCall]
    }
}

class AttachSync {
    static constexpr uintptr_t kScriptCallOld   = 0x53BFC7;  // call to the script engine, right after CWeather::Update
    static constexpr uintptr_t kScriptCallNew   = 0x53C131;  // after CWorld::Process
    static constexpr uintptr_t kScriptProcStock = 0x46A000;

    static constexpr int   kMaxDepth      = 8;
    static constexpr float kMinStep       = 0.01f;
    static constexpr float kMaxStep       = 500.0f;
    static constexpr float kPedMaxDist    = 6.0f;
    static constexpr float kCalmPos       = 0.02f;
    static constexpr float kCalmDot       = 0.99995f;
    static constexpr int   kStableFrames  = 12;
    static constexpr float kStablePos     = 0.01f;
    static constexpr float kStableDot     = 0.9999f;
    static constexpr float kMaxOffset     = 3.0f;
    static constexpr int   kRootGrace     = 120;
    static constexpr int   kTrackGrace    = 120;

    // AttachSync.ini (next to the .asi), section [AttachSync], reloaded every ~300 frames except the reorder keys.
    static inline int  cfgGrabbedPed = 1, cfgOccupants = 1, cfgGlobalPose = 1;
    static inline int  cfgReorder = 1, cfgAcceptOther = 0, cfgForce = 0;     // read once at startup
    static inline char iniPath[MAX_PATH] = {};

    struct Basis { CVector r, u, a, p; };
    struct Pose  { bool valid = false; CVector pos, r, u, a; };
    struct Track { CPhysical* parent = nullptr; Pose cand, learned; int stable = 0; int missing = 0; };

    struct Stats {
        unsigned vehChains = 0, vehMoved = 0, occupants = 0; float vehMax = 0.0f;
        unsigned heldFrames = 0, pedSeen = 0, pedRebuilt = 0, pedGlobal = 0, pedReverted = 0, pedLearned = 0;
        unsigned pedNoPose = 0, pedCalmSkip = 0, rootFromCache = 0;
        unsigned heldRendered = 0, heldCulled = 0;
        double rootDist = 0, pedPlayerPre = 0, pedPlayerPost = 0, pedObjPre = 0, pedObjPost = 0;
        float pedPostMax = 0.0f;
        double stepSum = 0, gapSum = 0; unsigned nStep = 0, nGap = 0;
        unsigned hookStart = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0, resyncFrame = 0xFFFFFFFF;
    static inline std::unordered_set<CPhysical*> done;

    static inline CVector curRenderPos, prevRenderPos;
    static inline bool haveCurRender = false, havePrevRender = false;

    // reorder state
    static inline bool        reorderTried = false, reorderActive = false;
    static inline const char* reorderStatus = "not tried yet";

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

    static void LoadCfg(bool startup) {
        if (!iniPath[0]) return;
        cfgGrabbedPed = GetPrivateProfileIntA("AttachSync", "GrabbedPed", 1, iniPath);
        cfgOccupants  = GetPrivateProfileIntA("AttachSync", "VehicleOccupants", 1, iniPath);
        cfgGlobalPose = GetPrivateProfileIntA("AttachSync", "GlobalPoseFallback", 1, iniPath);
        if (startup) {
            cfgReorder     = GetPrivateProfileIntA("AttachSync", "ReorderScripts", 1, iniPath);
            cfgAcceptOther = GetPrivateProfileIntA("AttachSync", "AcceptOtherTarget", 0, iniPath);
            cfgForce       = GetPrivateProfileIntA("AttachSync", "ForceOverwrite", 0, iniPath);
        }
    }

    // ======================= code patching helpers (used only by the verified reorder) =======================
    static bool ReadCallTarget(uintptr_t at, uintptr_t& target) {
        if (IsBadReadPtr((const void*)at, 5)) return false;
        const uint8_t* p = (const uint8_t*)at;
        if (p[0] != 0xE8) return false;
        int32_t rel;
        memcpy(&rel, p + 1, 4);
        target = at + 5 + (uintptr_t)(intptr_t)rel;
        return true;
    }

    static bool WriteBytes(uintptr_t at, const void* src, size_t n) {
        DWORD old = 0;
        if (!VirtualProtect((LPVOID)at, n, PAGE_EXECUTE_READWRITE, &old)) return false;
        memcpy((void*)at, src, n);
        VirtualProtect((LPVOID)at, n, old, &old);
        FlushInstructionCache(GetCurrentProcess(), (LPCVOID)at, n);
        return true;
    }

    static bool WriteCall(uintptr_t at, uintptr_t target) {
        uint8_t b[5];
        b[0] = 0xE8;
        int32_t rel = (int32_t)(target - (at + 5));
        memcpy(b + 1, &rel, 4);
        return WriteBytes(at, b, 5);
    }

    static void DumpBytes(const char* label, uintptr_t at) {
        if (IsBadReadPtr((const void*)at, 8)) { Log("%s %08X: unreadable\n", label, (unsigned)at); return; }
        const uint8_t* p = (const uint8_t*)at;
        Log("%s %08X: %02X %02X %02X %02X %02X %02X %02X %02X\n", label, (unsigned)at,
            p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
    }

    // Moves the script-engine call from before the world update (0x53BFC7) to after it (0x53C131).
    // Every precondition is checked first; on any mismatch nothing is modified and the reason is logged.
    static void ApplyReorder() {
        if (!cfgReorder) { reorderStatus = "disabled in ini"; return; }
        DumpBytes("script call, old site", kScriptCallOld);
        DumpBytes("script call, new site", kScriptCallNew);

        uintptr_t t1 = 0, t2 = 0;
        if (!ReadCallTarget(kScriptCallOld, t1)) {
            reorderStatus = "REFUSED: 0x53BFC7 is not a call (different exe version, or another mod / the CLEO 'process call' script already patched it)";
            return;
        }
        Log("script call at 0x53BFC7 currently targets %08X (stock %08X)\n", (unsigned)t1, (unsigned)kScriptProcStock);
        if (t1 != kScriptProcStock && !cfgAcceptOther) {
            reorderStatus = "REFUSED: 0x53BFC7 does not call 0x46A000 (another mod hooks it; set AcceptOtherTarget=1 to move that hook instead)";
            return;
        }
        const bool siteIsCall = ReadCallTarget(kScriptCallNew, t2);
        if (siteIsCall) Log("new site 0x53C131 currently calls %08X (kept: it runs right after the script engine)\n", (unsigned)t2);
        if (!siteIsCall && !cfgForce) {
            reorderStatus = "REFUSED: 0x53C131 is not a call, so its original instruction cannot be preserved (ForceOverwrite=1 overwrites it like the CLEO script does)";
            return;
        }

        uint8_t saved[5];
        memcpy(saved, (const void*)kScriptCallNew, 5);
        gScriptProc = t1;
        bool ok;
        if (siteIsCall) { gOrigCall = t2; ok = WriteCall(kScriptCallNew, (uintptr_t)&AttachSyncScriptSlot); }
        else            { ok = WriteCall(kScriptCallNew, t1); }
        if (!ok) { reorderStatus = "FAILED: could not write the new call site"; return; }

        static const uint8_t nops[5] = { 0x90, 0x90, 0x90, 0x90, 0x90 };
        if (!WriteBytes(kScriptCallOld, nops, 5)) {
            WriteBytes(kScriptCallNew, saved, 5);        // roll back so scripts never run twice or not at all
            reorderStatus = "FAILED: could not NOP the old call site (rolled back)";
            return;
        }
        reorderActive = true;
        reorderStatus = siteIsCall ? "APPLIED (trampoline, original call at the new site preserved)"
                                   : "APPLIED (overwrite mode, like the CLEO script)";
    }

    // ======================= geometry helpers =======================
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

    // ======================= grabbed vehicle + occupants (confirmed working) =======================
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

    // ======================= grabbed ped (070A hold task + 04F4 turret attach) =======================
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

            if (!haveOb) {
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
            if (t.parent != p->m_pAttachedTo) { t = Track(); t.parent = p->m_pAttachedTo; }
            t.missing = 0;

            Pose m = Measure(ob, pb);
            if (Similar(m, t.cand)) t.stable++; else t.stable = 0;
            t.cand = m;
            if (objCalm && t.stable >= kStableFrames && Mag(m.pos) < kMaxOffset) {
                t.learned = m;
                globalPose = m;
                stats.pedLearned++;
                learnedLog = m.pos; haveLearnedLog = true;
            }

            if (objCalm) {
                stats.pedCalmSkip++;
                stats.pedPlayerPost += dPlayerPre;
                stats.pedObjPost += dObj;
                continue;
            }

            const Pose* use = t.learned.valid ? &t.learned : ((cfgGlobalPose && globalPose.valid) ? &globalPose : nullptr);
            if (!use) {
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
            if (dPlayer > kPedMaxDist) {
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

    // ======================= frame driver =======================
    static void OnFirstRender() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (resyncFrame == f) return;
        resyncFrame = f;
        done.clear();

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
        // distance between the player's position where scripts ran and where it is at render time
        // (before the reorder this was one full step; after it, it should be ~0)
        if (reorderActive && gProbeHave && haveCurRender) { stats.gapSum += Mag(curRenderPos - gProbePos); stats.nGap++; }

        if (auto* pool = CPools::ms_pVehiclePool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (v && v->m_pAttachedTo) ResyncVehicleChain(v);
            }

        if (cfgGrabbedPed) HandleGrabbedPeds(); else { heldNow.clear(); tracks.clear(); }
        AgeTracks();
        heldLast = heldNow;
    }

    static void OnDraw() {
        if (!reorderTried) {              // first draw = frame boundary, and every other mod has installed its hooks by now
            reorderTried = true;
            ApplyReorder();
            Log("REORDER: %s\n", reorderStatus);
        }
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        LoadCfg(false);
        auto avg = [](double s, unsigned n) { return n ? s / n : 0.0; };
        unsigned hooks = gHookCount;
        Log("frame %u | ped %d occ %d global %d | REORDER %s | script-slot calls (total) %u | avg step %.3f, gap script-slot->render %.3f\n"
            "   VEHICLE chains %u moved %u max %.3f occupants %u\n"
            "   PED held frames %u seen %u rebuilt %u (global pose %u) reverted %u learned %u noPose %u calm %u | root from cache %u | held object->player %.3f | ped->player pre %.3f post %.3f (max post %.3f) | ped->object pre %.3f post %.3f\n"
            "   PED drawn %u, NOT drawn %u | learned local offset %.3f %.3f %.3f\n",
            f, cfgGrabbedPed, cfgOccupants, cfgGlobalPose, reorderActive ? "ACTIVE" : "off", hooks,
            avg(stats.stepSum, stats.nStep), avg(stats.gapSum, stats.nGap),
            stats.vehChains, stats.vehMoved, stats.vehMax, stats.occupants,
            stats.heldFrames, stats.pedSeen, stats.pedRebuilt, stats.pedGlobal, stats.pedReverted, stats.pedLearned,
            stats.pedNoPose, stats.pedCalmSkip, stats.rootFromCache,
            avg(stats.rootDist, stats.heldFrames),
            avg(stats.pedPlayerPre, stats.pedSeen), avg(stats.pedPlayerPost, stats.pedSeen), stats.pedPostMax,
            avg(stats.pedObjPre, stats.pedSeen), avg(stats.pedObjPost, stats.pedSeen),
            stats.heldRendered, stats.heldCulled,
            haveLearnedLog ? learnedLog.x : 0.0f, haveLearnedLog ? learnedLog.y : 0.0f, haveLearnedLog ? learnedLog.z : 0.0f);
        stats = Stats();
    }

public:
    AttachSync() {
        char path[MAX_PATH] = {};
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&AttachSyncProbe, &self);
        if (GetModuleFileNameA(self, path, MAX_PATH)) {
            char* slash = strrchr(path, '\\');
            if (slash) {
                slash[1] = 0;
                strcpy_s(iniPath, path);  strcat_s(iniPath, "AttachSync.ini");
                strcat_s(path, "AttachSync.log");
            } else strcpy_s(path, "AttachSync.log");
        } else strcpy_s(path, "AttachSync.log");
        logFile = fopen(path, "w");
        LoadCfg(true);
        Log("AttachSync v13 loaded (verified script-engine reorder; vehicle chains; grabbed ped pose; no corona hacks)\n");

        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed* p)   { OnFirstRender(); renderedNow.insert(p); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); tracks.clear(); heldNow.clear(); heldLast.clear(); renderedNow.clear(); renderedLast.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
