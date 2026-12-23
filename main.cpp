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
#include "CRenderer.h"
#include "CCamera.h"
#include "CCoronas.h"
#include "CRegisteredCorona.h"
#include "mm_follow.h"
#include "fx_bone.h"
#include "fx_world.h"
#include "fx_blood.h"
#include "keep_held.h"
#include "keep_070a.h"
#include <tlhelp32.h>
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#ifdef _MSC_VER
#include <intrin.h>
#endif

using namespace plugin;

// Captures every call to CCoronas::RegisterCorona (0x6FC580) made by the game and by scripts (opcodes 024F / 04D5),
// without reading the corona array. That array can be moved by limit adjusters, which is why reading it found nothing.
// A captured registration can be replayed later with a corrected position: same id, so the game updates the same corona.
namespace cr {
    struct Rec { unsigned a[24]; float x, y, z; };      // 24 stack dwords (the function takes 21), plus the position value
    static std::vector<Rec> recs;
    static bool recording = false, hooked = false;
    static unsigned dropped = 0;                        // registrations that did not fit in the capture list
    static const size_t kMaxRecs = 16384;

    static unsigned long long recCycles = 0, recCalls = 0, tsc0 = 0;   // time spent inside the hook itself (CPU cycles), for the log

    static void RecordBody(const unsigned* args) {
        if (!recording) return;
        if (recs.size() >= kMaxRecs) { dropped++; return; }
        if (args[1] != 0) return;                       // attached to an entity: the game moves it itself
        const float* p = reinterpret_cast<const float*>(args[6]);
        // No IsBadReadPtr here (it is slow and this runs for every corona): the original function reads this same
        // pointer right after, so a bad one would fault there anyway.
        if (reinterpret_cast<uintptr_t>(p) < 0x10000u) return;
        Rec r;
        memcpy(r.a, args, sizeof(r.a));
        r.x = p[0]; r.y = p[1]; r.z = p[2];
        recs.push_back(r);
    }

    static void __cdecl Record(const unsigned* args) {
#ifdef _MSC_VER
        const unsigned long long t0 = __rdtsc();
        RecordBody(args);
        recCycles += __rdtsc() - t0;
        recCalls++;
#else
        RecordBody(args);
#endif
    }

    // Replaces each call to RegisterCorona: records the arguments, then continues into the original with the stack untouched.
    __declspec(naked) static void Thunk() {
        __asm {
            pushad
            pushfd
            lea eax, [esp + 40]
            push eax
            call Record
            add esp, 4
            popfd
            popad
            mov eax, 0x6FC580
            jmp eax
        }
    }

    // Calls the original RegisterCorona with a copy of recorded arguments (cdecl, caller cleans up).
    static void Replay(const unsigned* a) {
        __asm {
            mov esi, a
            mov ecx, 24
        again:
            push dword ptr [esi + ecx * 4 - 4]
            dec ecx
            jnz again
            mov eax, 0x6FC580
            call eax
            add esp, 96
        }
    }
}

class AttachSync {
    static constexpr int   kMaxDepth      = 8;
    static constexpr int   kMaxCoronas    = 64;
    static constexpr float kMaxStep       = 500.0f;
    static constexpr float kPedMaxDist    = 6.0f;
    static constexpr float kCalmPos       = 0.02f;
    static constexpr float kCalmDot       = 0.99995f;
    static constexpr int   kStableFrames  = 12;
    static constexpr float kStablePos     = 0.01f;
    static constexpr float kStableDot     = 0.9999f;
    static constexpr float kMaxOffset     = 3.0f;
    static constexpr float kCfgTol        = 0.08f;     // engine pose within this of PedOffset counts as "correct, learn it"
    static constexpr int   kRootGrace     = 120;
    static constexpr int   kTrackGrace    = 120;
    static constexpr float kLocalTol      = 0.05f;     // a corona is "bound" if its local offset stays this constant
    static constexpr float kReapplyPos    = 0.0005f;   // render-time check: matrix drifted from what we set this frame
    static constexpr float kReapplyDot    = 0.99999f;
    static constexpr float kTrackTol      = 0.30f;     // relative-pose change accepted as a real adjustment (not lag)

    // AttachSync.ini (next to the .asi), section [AttachSync], reloaded every ~300 frames.
    static inline int   cfgEarlyHook = 1, cfgEarlySector = 1, cfgForceVisible = 1, cfgCoronaBlind = 1, cfgCoronaHook = 1, cfgObjChain = 1, cfgObjKeepRot = 1, cfgPedTrack = 1, cfgRigFollow = 1;
    static inline int   cfgGrabbedPed = 1, cfgOccupants = 1, cfgGlobalPose = 1, cfgPedAligned = 1, cfgCoronas = 1, cfgRootResync = 1;
    static inline int   cfgGlowEye = 1, cfgEyeStreak = 3;
    // v37.5: particles on the player's bones (0883). Self-contained: own hook (g_fx.Update), own state (fx_bone.h).
    static inline int   cfgParticleBone = 1;
    static inline fxb::BoneFix fxBone;
    static inline unsigned fxBoneCount = 0;
    static inline bool fxBoneLogged = false;
    // Motion Matching follow (v35): grabbed peds / vehicles / held rig follow the skeleton changes Motion Matching makes at render time.
    static inline int   cfgMmFollow = 1, cfgMmBone = 1, cfgMmAll = 1, cfgMmTrans = 1, cfgMmClip = 1, cfgMmAuto = 0, cfgMmCarry = 1;     // bone 1 = pelvis (hierarchy node id); cfgMmCarry (v36.2): tell Motion Matching a grabbed ped is on the player
    static inline char  cfgMmModule[64] = "MotionMatching.asi";
    // v37: heat vision / beam uses the SAME carry calm as a grabbed ped.
    static inline int   cfgCalmHeat = 1, cfgHeatModel = 3106;
    static inline float cfgCoronaRadius = 6.0f, cfgBlindRadius = 12.0f;
    static inline CVector cfgPedOff = CVector(0.0f, -0.2f, -0.15f);
    static inline char  iniPath[MAX_PATH] = {};

    struct Basis { CVector r, u, a, p; };
    struct Pose  { bool valid = false; CVector pos, r, u, a; };
    struct Track { CPhysical* parent = nullptr; CPhysical* root = nullptr; Pose cand, learned, rel; int stable = 0; int missing = 0; int rejRun = 0; };
    struct Cand  { CPhysical* e = nullptr; bool player = false; unsigned key = 0; Basis s; };
    struct Binding { int idx = 0; unsigned ckey = 0; CVector scriptPos, local; CPhysical* e = nullptr; bool player = false; };

    struct Stats {
        unsigned vehChains = 0, vehMoved = 0, occupants = 0; float vehMax = 0.0f;
        unsigned heldFrames = 0, pedSeen = 0, pedRebuilt = 0, pedGlobal = 0, pedAssumed = 0, pedReverted = 0, pedLearned = 0;
        unsigned pedNoPose = 0, pedCalmSkip = 0, rootFromCache = 0;
        unsigned heldRendered = 0, heldCulled = 0;
        unsigned pedMultiPass = 0, pedReapplied = 0, rootResynced = 0, pedEarly = 0;
        unsigned coronaDrawSum = 0, drawN = 0, hookCalls = 0, pedForcedVisible = 0, coronaBlind = 0, coronaSnapSum = 0, coronaSnapIdSum = 0, candMax = 0, coronaRecSum = 0, coronaReplayed = 0, objChains = 0, chainCalls = 0, chainSkipLoop = 0, chainSkipVeh = 0, chainSkipPed = 0, chainNoRw = 0, pedTrackNow = 0, pedTrackPrev = 0, pedTrackRej = 0, rigN = 0;
        double rigDeltaSum = 0; float rigDeltaMax = 0.0f;
        unsigned ndN = 0, ndBehind = 0, ndInvisible = 0, dN = 0;
        double ndCos = 0, ndDist = 0, dCos = 0, dDist = 0;
        double rootDist = 0, pedPlayerPre = 0, pedPlayerPost = 0, pedObjPre = 0, pedObjPost = 0;
        float pedPostMax = 0.0f;
        double stepSum = 0; unsigned nStep = 0;
        unsigned coronaActive = 0, coronaScriptN = 0, coronaBound = 0, coronaShifted = 0, coronaFresh = 0, candCount = 0;
        unsigned eyeBound = 0, eyeStale = 0, eyeSnap = 0, coronaSame = 0, timedN = 0, scriptN = 0;
        double replayMs = 0, frameMs = 0, scriptMs = 0; float replayMax = 0.0f, frameMax = 0.0f;
        float coronaMax = 0.0f;
        unsigned mmFrames = 0, mmRaw = 0, mmPost = 0, mmMoved = 0, mmIdentity = 0, mmBadBone = 0, mmNotWorld = 0, mmNoDelta = 0, mmCarry = 0;
        float mmMaxAng = 0.0f, mmMaxShift = 0.0f;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0, resyncFrame = 0xFFFFFFFF;
    static inline int bindLogged = 0;
    static inline std::unordered_set<CPhysical*> done;

    static inline CVector curRenderPos, prevRenderPos;
    static inline bool haveCurRender = false, havePrevRender = false;

    // grabbed-ped state
    static inline std::unordered_map<CPed*, Track> tracks;
    static inline Pose globalPose, assumedPose;
    static inline CPhysical* cachedRoot = nullptr;
    static inline int rootMissing = 0;
    static inline std::unordered_map<CPhysical*, Basis> prevObjs, curObjs;   // per-root matrices for the "object is still" test
    static inline std::unordered_map<CPed*, Basis> fixedPeds;                // final matrix we set this frame (reapplied on later render passes)
    struct VisInfo { float cosA = 1.0f, dist = 0.0f; bool vis = true; };
    static inline std::unordered_map<CPed*, VisInfo> visPrev, visCur;       // camera-relative data of held peds at visibility time
    static inline std::unordered_map<CPed*, CVector> heldOffsets;
    static inline std::unordered_map<CPed*, Basis> engineBasis;              // the engine's own pose of held peds, before early placement            // held ped position relative to the player, from the last final frame
    static inline std::unordered_set<CPed*> heldNow, heldLast, renderedNow, renderedLast;
    // v37.1: actors put (04F4) on an object that is attached straight to the player (069B) - NOT the hold-task object of a grab. The engine places them.
    static inline std::unordered_set<CPed*> directRiders;
    static inline int cfgDirectAttach = 1;
    static inline bool directLogged = false;
    // v37.2: GrabObj / GrabMS = a prop (069A) on a helper object held with 070A. Recognised by the PROP's model; each script has its own switch.
    static constexpr int kPropObj = 0, kPropMs = 1;
    static inline int  cfgProp[2] = { 1, 1 };
    static inline std::unordered_set<int> cfgPropModels[2];
    static inline std::unordered_set<CPhysical*> propRoots, propKids;      // held helper objects / everything hanging on them (this frame)
    static inline std::vector<CPhysical*> propOrder;                        // propKids, parents before children
    static inline bool propLogged[2] = { false, false };
    static inline int cfgPropEarly = 1;                                     // v37.4: early placement for the visibility scan (as for a held ped)
    static inline std::unordered_map<CPhysical*, CVector> propOffsets, propEngPos;
    static inline bool haveLearnedLog = false;
    static inline CVector learnedLog;
    static inline float learnedAxes[3] = { 0, 0, 0 };

    // corona state
    static inline bool haveSnap = false;                                       // set by the pre-visibility hook, consumed by BindCoronas
    static inline bool snapValid[kMaxCoronas] = {};
    static inline unsigned snapId[kMaxCoronas] = {};
    static inline CVector snapPos[kMaxCoronas];
    static inline std::vector<Cand> cands;
    static inline std::vector<Binding> bindings;
    static inline std::unordered_map<unsigned, Basis> prevBasis, curBasis;
    static inline std::unordered_map<unsigned long long, CVector> prevLocal, nextLocal;

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list a; va_start(a, fmt);
        vfprintf(logFile, fmt, a);
        va_end(a);
        fflush(logFile);
    }

    static float Mag(const CVector& v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }
    static float Dot(const CVector& a, const CVector& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

    static void LoadProp(int k, const char* key, const char* modelsKey, const char* def) {
        cfgProp[k] = GetPrivateProfileIntA("AttachSync", key, 1, iniPath);
        char buf[256] = {};
        GetPrivateProfileStringA("AttachSync", modelsKey, def, buf, sizeof(buf), iniPath);
        cfgPropModels[k].clear();
        for (const char* c = buf; *c && *c != ';'; ) {
            char* end = nullptr;
            const long v = strtol(c, &end, 10);
            if (end == c) { ++c; continue; }
            cfgPropModels[k].insert((int)v); c = end;
        }
    }

    static void LoadCfg() {
        if (!iniPath[0]) return;
        cfgGrabbedPed = GetPrivateProfileIntA("AttachSync", "GrabbedPed", 1, iniPath);
        cfgOccupants  = GetPrivateProfileIntA("AttachSync", "VehicleOccupants", 1, iniPath);
        cfgGlobalPose = GetPrivateProfileIntA("AttachSync", "GlobalPoseFallback", 1, iniPath);
        cfgPedAligned = GetPrivateProfileIntA("AttachSync", "PedAssumeAligned", 1, iniPath);
        cfgCoronas    = GetPrivateProfileIntA("AttachSync", "Coronas", 1, iniPath);
        cfgRootResync = GetPrivateProfileIntA("AttachSync", "RootResync", 1, iniPath);
        cfgEarlyHook  = GetPrivateProfileIntA("AttachSync", "EarlyHook", 1, iniPath);
        cfgEarlySector = GetPrivateProfileIntA("AttachSync", "EarlySectorRefresh", 1, iniPath);
        cfgForceVisible = GetPrivateProfileIntA("AttachSync", "ForceHeldVisible", 1, iniPath);
        cfgCoronaBlind = GetPrivateProfileIntA("AttachSync", "CoronaBlind", 1, iniPath);
        cfgCoronaHook  = GetPrivateProfileIntA("AttachSync", "CoronaHook", 1, iniPath);
        cfgObjChain    = GetPrivateProfileIntA("AttachSync", "ObjectChainResync", 1, iniPath);
        cfgObjKeepRot  = GetPrivateProfileIntA("AttachSync", "ObjectKeepOrientation", 1, iniPath);
        cfgPedTrack    = GetPrivateProfileIntA("AttachSync", "PedTrackRelative", 1, iniPath);
        cfgRigFollow   = GetPrivateProfileIntA("AttachSync", "RigFollowPlayer", 1, iniPath);
        cfgGlowEye     = GetPrivateProfileIntA("AttachSync", "GlowEyeBoneRebase", 1, iniPath);
        cfgParticleBone = GetPrivateProfileIntA("AttachSync", "ParticleBoneFix", 1, iniPath);
        fxw::enabled    = GetPrivateProfileIntA("AttachSync", "WorldFxFix", 1, iniPath) != 0;
        {
            char fr[32] = {};
            GetPrivateProfileStringA("AttachSync", "WorldFxRadius", "6.0", fr, sizeof(fr), iniPath);
            const float v = (float)atof(fr);
            if (v > 0.2f && v < 50.0f) fxw::radius = v;
        }
        fxblood::enabled = GetPrivateProfileIntA("AttachSync", "BloodFix", 1, iniPath) != 0;
        {
            char br[32] = {};
            GetPrivateProfileStringA("AttachSync", "BloodFixRadius", "6.0", br, sizeof(br), iniPath);
            const float v = (float)atof(br);
            if (v > 0.2f && v < 50.0f) fxblood::radius = v;
        }
        keep::enabled = GetPrivateProfileIntA("AttachSync", "KeepHeldObject", 1, iniPath) != 0;
        keep070::enabled = GetPrivateProfileIntA("AttachSync", "KeepHeld070A", 1, iniPath) != 0;
        cfgEyeStreak   = GetPrivateProfileIntA("AttachSync", "GlowEyeStreak", 3, iniPath);
        if (cfgEyeStreak < 2) cfgEyeStreak = 2;
        cfgMmFollow    = GetPrivateProfileIntA("AttachSync", "MotionMatchingFollow", 1, iniPath);
        cfgMmBone      = GetPrivateProfileIntA("AttachSync", "MotionMatchingBone", 1, iniPath);
        cfgMmAll       = GetPrivateProfileIntA("AttachSync", "MotionMatchingAllAttached", 1, iniPath);
        cfgMmClip      = GetPrivateProfileIntA("AttachSync", "MotionMatchingClipYaw", 1, iniPath);
        cfgMmAuto      = GetPrivateProfileIntA("AttachSync", "MotionMatchingAutoSpace", 0, iniPath);
        cfgMmTrans     = GetPrivateProfileIntA("AttachSync", "MotionMatchingTranslation", 1, iniPath);
        cfgMmCarry     = GetPrivateProfileIntA("AttachSync", "MotionMatchingCarryCalm", 1, iniPath);
        LoadProp(kPropObj, "GrabObj", "GrabObjModels", "1226 1231 1232 1290 1294 1297 3853");
        LoadProp(kPropMs,  "GrabMS",  "GrabMSModels",  "345");
        cfgPropEarly = GetPrivateProfileIntA("AttachSync", "GrabPropEarlyPlace", 1, iniPath);
        cfgDirectAttach = GetPrivateProfileIntA("AttachSync", "DirectAttachExact", 1, iniPath);
        cfgCalmHeat    = GetPrivateProfileIntA("AttachSync", "MotionMatchingCalmHeatVision", 1, iniPath);
        cfgHeatModel   = GetPrivateProfileIntA("AttachSync", "HeatVisionModel", 3106, iniPath);
        GetPrivateProfileStringA("AttachSync", "MotionMatchingModule", "MotionMatching.asi", cfgMmModule, sizeof(cfgMmModule), iniPath);
        char buf[96] = {};
        GetPrivateProfileStringA("AttachSync", "CoronaRadius", "6.0", buf, sizeof(buf), iniPath);
        float r = (float)atof(buf);
        if (r > 0.5f && r < 50.0f) cfgCoronaRadius = r;
        GetPrivateProfileStringA("AttachSync", "CoronaBlindRadius", "12.0", buf, sizeof(buf), iniPath);
        r = (float)atof(buf);
        if (r > 0.2f && r < 50.0f) cfgBlindRadius = r;
        GetPrivateProfileStringA("AttachSync", "PedOffset", "0.0 -0.2 -0.15", buf, sizeof(buf), iniPath);
        float x = 0.0f, y = -0.2f, z = -0.15f;
        if (sscanf(buf, "%f %f %f", &x, &y, &z) == 3) cfgPedOff = CVector(x, y, z);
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

    static bool Differs(const Basis& a, const Basis& b) {
        return Mag(a.p - b.p) > kReapplyPos || Dot(a.r, b.r) < kReapplyDot ||
               Dot(a.u, b.u) < kReapplyDot  || Dot(a.a, b.a) < kReapplyDot;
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

    static bool IsLiveObject(CPhysical* e) {
        auto* pool = CPools::ms_pObjectPool;
        if (!pool || !e) return false;
        for (int i = 0; i < pool->m_nSize; ++i)
            if ((CPhysical*)pool->GetAt(i) == e) return true;
        return false;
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

    // Attached objects (script-built rigs such as EX -> EX2 -> H/M) are positioned by the engine one link at a time in
    // pool order. A child processed before its parent keeps last frame's pose, so by render time it can be a frame or
    // two behind the root. Re-run the attachment from the root down, exactly as for vehicles. Chains rooted at another ped
    // (held objects) or at a vehicle are left alone; one rooted at the player is resynced.
    static void ResyncObjectChain(CObject* o) {
        stats.chainCalls++;
        CPhysical* chain[kMaxDepth];
        int n = 0;
        for (CPhysical* cur = o; cur && n < kMaxDepth; ) {
            chain[n++] = cur;
            CPhysical* parent = cur->m_pAttachedTo;
            if (!parent) break;
            cur = parent;
        }
        CPhysical* top = chain[n - 1];
        if (top->m_pAttachedTo) { stats.chainSkipLoop++; return; }                       // loop or chain too deep
        if (top->m_nType == ENTITY_TYPE_VEHICLE) { stats.chainSkipVeh++; return; }
        if (top->m_nType == ENTITY_TYPE_PED && top != (CPhysical*)FindPlayerPed(-1)) { stats.chainSkipPed++; return; }
        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo || !c->m_matrix) continue;
            if (c->m_nType != ENTITY_TYPE_OBJECT) continue;
            if (propKids.count(c)) continue;                              // v37.2: PlaceGrabProps()
            if (!done.insert(c).second) continue;
            Basis oldB{}, parB{};
            const bool haveOld = Capture(c, oldB) && Capture(c->m_pAttachedTo, parB);
            c->PositionAttachedEntity();
            // v37.1: an object attached straight to the player (069B) takes position AND rotation from the player; never put an older orientation back.
            const bool direct = cfgDirectAttach && c->m_pAttachedTo == (CPhysical*)FindPlayerPed(-1) && c->m_nModelIndex != cfgHeatModel;
            if (cfgObjKeepRot && haveOld && !direct) {
                // The engine's call also rewrites the orientation from the parent, which throws away an orientation a
                // script set on purpose (aiming) and moves offsets with the wrong frame. Keep what the object had and
                // fix only the lag: the child's offset from its parent is constant in the child's own frame, so it is
                // measured from the engine result and re-applied around the parent's final position.
                Basis engB{};
                if (Capture(c, engB)) {
                    const CVector keep = ToLocal(engB, parB.p - engB.p);
                    const CVector off = FromLocal(oldB, keep);
                    c->m_matrix->right = oldB.r; c->m_matrix->up = oldB.u; c->m_matrix->at = oldB.a;
                    c->m_matrix->pos = CVector(parB.p.x - off.x, parB.p.y - off.y, parB.p.z - off.z);
                }
            }
            // Helper objects such as model 3106 may have no render object at all: the matrix is all that matters for them.
            if (c->m_pRwObject) { c->UpdateRwMatrix(); c->UpdateRwFrame(); }
            else stats.chainNoRw++;
            stats.objChains++;
        }
    }

    // ======================= GrabObj / GrabMS (v37.2) =======================
    // These rigs belong to the HAND (hold task). The heat-vision logic (rig follow, keep-orientation) and the Motion Matching estimate must
    // not touch what hangs on the helper: the engine's own call places it, once, after the helper has its final matrix.
    static void CollectGrabProps() {
        propRoots.clear(); propKids.clear(); propOrder.clear();
        CPlayerPed* pl = FindPlayerPed(-1);
        auto* pool = CPools::ms_pObjectPool;
        if (!pl || !pool) return;
        CPhysical* held = FindHeldRootViaTask();
        for (int i = 0; i < pool->m_nSize; ++i) {
            CObject* o = pool->GetAt(i);
            if (!o || !o->m_pAttachedTo) continue;
            int k = -1;
            for (int j = 0; j < 2; ++j) if (cfgProp[j] && cfgPropModels[j].count(o->m_nModelIndex)) k = j;
            if (k < 0) continue;
            CPhysical* root = o;                                   // the object in the hand: top of the chain (or directly below the player)
            for (int d = 0; d < kMaxDepth && root->m_pAttachedTo && root->m_pAttachedTo != (CPhysical*)pl; ++d) root = root->m_pAttachedTo;
            if (root == (CPhysical*)o || root->m_nType != ENTITY_TYPE_OBJECT) continue;
            if (root != held && Mag(root->GetPosition() - pl->GetPosition()) > 5.0f) continue;
            propRoots.insert(root);
            if (!propLogged[k]) { propLogged[k] = true; Log("%s prop found (model %d on a held helper): placed by its own path\n", k == kPropObj ? "GrabObj" : "GrabMS", (int)o->m_nModelIndex); }
        }
        if (propRoots.empty()) return;
        for (int depth = 1; depth <= kMaxDepth; ++depth)          // ordered by distance from the helper
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (!o || !o->m_pAttachedTo) continue;
                CPhysical* e = o;
                int d = 0;
                while (e && !propRoots.count(e) && d < kMaxDepth) { e = e->m_pAttachedTo; ++d; }
                if (e && d == depth) { propKids.insert(o); propOrder.push_back(o); }
            }
    }

    // v37.4: before the visibility scan the prop is still at last frame's engine spot (off screen when flying fast, so never drawn).
    // Put it near the player for the scan; RestoreGrabProps() undoes this, then PlaceGrabProps() builds the exact pose.
    static void EarlyPlaceProps() {
        propEngPos.clear();
        CPlayerPed* pl = FindPlayerPed(-1);
        auto* pool = CPools::ms_pObjectPool;
        if (!cfgPropEarly || !cfgEarlyHook || propOffsets.empty() || !pl || !pool) return;
        const CVector pp = pl->GetPosition();
        for (int i = 0; i < pool->m_nSize; ++i) {
            CObject* o = pool->GetAt(i);
            if (!o || !o->m_matrix || !o->m_pAttachedTo) continue;          // thrown / detached: leave it alone
            auto it = propOffsets.find(o);
            if (it == propOffsets.end()) continue;
            propEngPos[o] = o->m_matrix->pos;
            o->m_matrix->pos = CVector(pp.x + it->second.x, pp.y + it->second.y, pp.z + it->second.z);
            if (cfgEarlySector) o->RemoveAndAdd();
        }
    }

    static void RestoreGrabProps() {
        if (propEngPos.empty()) return;
        if (auto* pool = CPools::ms_pObjectPool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (!o || !o->m_matrix) continue;
                auto it = propEngPos.find(o);
                if (it != propEngPos.end()) o->m_matrix->pos = it->second;
            }
        propEngPos.clear();
    }

    static void PlaceGrabProps() {
        propOffsets.clear();
        for (CPhysical* c : propOrder) {
            if (!c->m_pAttachedTo || !c->m_matrix) continue;
            c->PositionAttachedEntity();
            if (c->m_pRwObject) { c->UpdateRwMatrix(); c->UpdateRwFrame(); }
            const CVector off = c->GetPosition() - curRenderPos;
            if (Mag(off) < 15.0f) propOffsets[c] = off;
        }
    }

    // A script rig (EX -> EX2 -> H/M) that is placed relative to the player at script time ends up a frame off from
    // the player that is actually drawn, which shows at speed as a beam leading or trailing the body. The rig's
    // offset from the drawn player is constant, so it is learned while everything is still and then re-applied to the
    // whole rig around the player's final pose every frame.
    struct Rig { CVector c, lastRaw, lastPl; bool valid = false, haveLast = false; int age = 0; };
    static inline std::unordered_map<CPhysical*, Rig> rigs;

    static void FollowPlayerRigs() {
        CPlayerPed* pl = FindPlayerPed(-1);
        auto* pool = CPools::ms_pObjectPool;
        if (!pl || !pool) return;
        Basis pb{};
        if (!Capture(pl, pb)) return;
        std::unordered_set<CPhysical*> roots;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CObject* o = pool->GetAt(i);
            if (!o || !o->m_pAttachedTo) continue;
            CPhysical* top = TopOf(o);
            if (!top || top == (CPhysical*)pl || top->m_nType != ENTITY_TYPE_OBJECT || !top->m_matrix) continue;
            if (Mag(top->GetPosition() - pb.p) > 5.0f) continue;
            // v37.2 / v37.3: whatever is held in the hand (GrabObj / GrabMS / any hold task) follows the hand, never a learned spot
            if (propRoots.count(top) || top == FindHeldRootViaTask() || top == cachedRoot || keep070::IsPlayers(top)) { rigs.erase(top); continue; }
            roots.insert(top);
        }
        for (CPhysical* top : roots) {
            Rig& r = rigs[top];
            Basis tb{};
            if (!Capture(top, tb)) continue;
            const CVector cNow = ToLocal(pb, tb.p - pb.p);
            const bool still = r.haveLast && Mag(tb.p - r.lastRaw) < 0.01f && Mag(pb.p - r.lastPl) < 0.01f;
            r.lastRaw = tb.p; r.lastPl = pb.p; r.haveLast = true;
            r.age++;
            if (!r.valid) {
                if ((still || r.age > 90) && Mag(cNow) < 8.0f) { r.c = cNow; r.valid = true; }
            } else if (still) {
                r.c = CVector(r.c.x * 0.9f + cNow.x * 0.1f, r.c.y * 0.9f + cNow.y * 0.1f, r.c.z * 0.9f + cNow.z * 0.1f);
            }
            if (!r.valid) continue;
            const CVector off = FromLocal(pb, r.c);
            const CVector delta(pb.p.x + off.x - tb.p.x, pb.p.y + off.y - tb.p.y, pb.p.z + off.z - tb.p.z);
            const float dl = Mag(delta);
            if (dl < 0.0005f || dl > 30.0f) continue;
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (!o || !o->m_matrix) continue;
                if ((CPhysical*)o != top && !(o->m_pAttachedTo && TopOf(o) == top)) continue;
                o->m_matrix->pos.x += delta.x; o->m_matrix->pos.y += delta.y; o->m_matrix->pos.z += delta.z;
                if (o->m_pRwObject) { o->UpdateRwMatrix(); o->UpdateRwFrame(); }
            }
            stats.rigN++;
            stats.rigDeltaSum += dl;
            if (dl > stats.rigDeltaMax) stats.rigDeltaMax = dl;
        }
        if (rigs.size() > 64) rigs.clear();
    }

    // ======================= grabbed ped (hold task or plain attach) =======================
    static CPhysical* FindHeldRootViaTask() {
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p || !p->m_pIntelligence) return nullptr;
        CTaskSimpleHoldEntity* t = p->m_pIntelligence->GetTaskHold(false);
        if (!t) t = p->m_pIntelligence->GetTaskHold(true);
        if (!t || !t->m_pEntityToHold) return keep070::PlayerRoot();      // 070A objects kept without a task
        CEntity* e = t->m_pEntityToHold;
        if (e->m_nType != ENTITY_TYPE_OBJECT) return nullptr;
        return static_cast<CPhysical*>(e);
    }

    // Walk up from the ped. The root is the held object (task), or an object attached to the player ped.
    // Peds attached to any other object (mission peds, scripted props...) are NOT grabbed peds and are left alone.
    static CPhysical* ResolveRoot(CPed* p, CPhysical* taskRoot, CPhysical* player) {
        CPhysical* e = p->m_pAttachedTo;
        for (int d = 0; e && d < kMaxDepth; ++d) {
            if (e == taskRoot) return e;
            if (e->m_nType == ENTITY_TYPE_OBJECT && player && e->m_pAttachedTo == player) return e;
            e = e->m_pAttachedTo;
        }
        return nullptr;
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

    static CVector Cross(const CVector& a, const CVector& b) {
        return CVector(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }
    static CVector Norm(const CVector& v) {
        const float m = Mag(v);
        return m > 1e-6f ? CVector(v.x / m, v.y / m, v.z / m) : v;
    }
    static float PoseDev(const Pose& a, const Pose& b) {
        return Mag(a.pos - b.pos) + (1.0f - Dot(a.r, b.r)) + (1.0f - Dot(a.u, b.u)) + (1.0f - Dot(a.a, b.a));
    }
    static Pose BlendPose(const Pose& a, const Pose& b, float w) {
        Pose r;
        r.valid = true;
        r.pos = CVector(a.pos.x + (b.pos.x - a.pos.x) * w, a.pos.y + (b.pos.y - a.pos.y) * w, a.pos.z + (b.pos.z - a.pos.z) * w);
        const CVector rr = Norm(CVector(a.r.x + (b.r.x - a.r.x) * w, a.r.y + (b.r.y - a.r.y) * w, a.r.z + (b.r.z - a.r.z) * w));
        CVector uu(a.u.x + (b.u.x - a.u.x) * w, a.u.y + (b.u.y - a.u.y) * w, a.u.z + (b.u.z - a.u.z) * w);
        const float d = Dot(uu, rr);
        uu = Norm(CVector(uu.x - rr.x * d, uu.y - rr.y * d, uu.z - rr.z * d));
        r.r = rr; r.u = uu; r.a = Cross(rr, uu);
        return r;
    }

    static void AgeTracks() {
        for (auto it = tracks.begin(); it != tracks.end(); ) {
            if (heldNow.count(it->first)) { ++it; continue; }
            if (++it->second.missing > kTrackGrace) it = tracks.erase(it); else ++it;
        }
    }

    // The ped's pose relative to its root object is learned whenever the engine's own placement is trustworthy
    // (object still, or placement matches PedOffset) and is kept. While the engine's placement lags, the ped is
    // rebuilt from that pose. The result is remembered in fixedPeds so later render passes can reapply it.
    static void HandleGrabbedPeds() {
        heldNow.clear();
        fixedPeds.clear();
        directRiders.clear();
        if (!haveCurRender) return;
        auto* pool = CPools::ms_pPedPool;
        if (!pool) return;

        CPhysical* taskRoot = FindHeldRootViaTask();
        if (taskRoot) { cachedRoot = taskRoot; rootMissing = 0; }
        else if (cachedRoot && (++rootMissing > kRootGrace || !IsLiveObject(cachedRoot))) { cachedRoot = nullptr; rootMissing = 0; }

        CPhysical* player = FindPlayerPed(-1);
        struct RootInfo { Basis b, prev; bool calm = false, hasPrev = false; };
        std::unordered_map<CPhysical*, RootInfo> roots;
        curObjs.clear();

        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || !p->m_pAttachedTo) continue;
            CPhysical* root = ResolveRoot(p, cachedRoot, player);
            if (!root) continue;

            // v37.1: 069B + 04F4 (FlyGrab). None of the grab reconstruction below (learned / global pose, PedOffset) applies to this actor,
            // and nothing may be learned from it. PlaceDirectRiders() puts it where the engine says, after every object is final.
            if (cfgDirectAttach && root != cachedRoot && root->m_pAttachedTo == player) {
                directRiders.insert(p);
                heldNow.insert(p);              // keeps the early visibility placement
                tracks.erase(p);
                continue;
            }

            auto rit = roots.find(root);
            if (rit == roots.end()) {
                // An object attached straight to a ped is positioned by the engine before the ped's final pose: refresh it.
                if (cfgRootResync && root != cachedRoot && root->m_pAttachedTo &&
                    root->m_pAttachedTo == player && root->m_pRwObject) {
                    root->PositionAttachedEntity();
                    root->UpdateRwMatrix();
                    root->UpdateRwFrame();
                    stats.rootResynced++;
                }
                RootInfo ri;
                if (!Capture(root, ri.b)) continue;
                auto pv = prevObjs.find(root);
                if (pv != prevObjs.end()) { ri.prev = pv->second; ri.hasPrev = true; }
                ri.calm = pv != prevObjs.end() &&
                          Mag(ri.b.p - pv->second.p) < kCalmPos &&
                          Dot(ri.b.r, pv->second.r) > kCalmDot && Dot(ri.b.u, pv->second.u) > kCalmDot && Dot(ri.b.a, pv->second.a) > kCalmDot;
                curObjs[root] = ri.b;
                stats.heldFrames++;
                stats.rootDist += Mag(ri.b.p - curRenderPos);
                if (root != taskRoot) stats.rootFromCache++;
                rit = roots.emplace(root, ri).first;
            }
            const Basis ob = rit->second.b;
            const bool objCalm = rit->second.calm;

            Basis pb{};
            if (!Capture(p, pb)) continue;
            heldNow.insert(p);
            stats.pedSeen++;
            const float dObj = Mag(pb.p - ob.p);
            const float dPlayerPre = Mag(pb.p - curRenderPos);
            stats.pedObjPre += dObj;
            stats.pedPlayerPre += dPlayerPre;

            Track& t = tracks[p];
            if (t.root != root) { t = Track(); t.root = root; }      // same root object: keep what was learned even if the mod re-attached the ped
            t.parent = p->m_pAttachedTo;
            t.missing = 0;

            Pose m = Measure(ob, pb);
            if (Similar(m, t.cand)) t.stable++; else t.stable = 0;
            t.cand = m;
            const bool nearCfg = Mag(m.pos - cfgPedOff) < kCfgTol;
            if ((objCalm && t.stable >= kStableFrames && Mag(m.pos) < kMaxOffset) || (nearCfg && t.stable >= 2)) {
                t.learned = m;
                t.rel = m;
                globalPose = m;
                stats.pedLearned++;
                learnedLog = m.pos; haveLearnedLog = true;
                learnedAxes[0] = m.r.x; learnedAxes[1] = m.u.y; learnedAxes[2] = m.a.z;
            }

            if (objCalm) {                       // engine placement is exact while the object is still
                if (cfgPedTrack) t.rel = m;
                stats.pedCalmSkip++;
                stats.pedPlayerPost += dPlayerPre;
                stats.pedObjPost += dObj;
                continue;
            }

            // Which pose is the engine's pose relative to: the current object pose, or last frame's (the ped was updated
            // before the object)? The relative pose changes slowly, so the right one is the one that fits last frame's
            // relative pose. If it already fits the current object the engine pose is left completely alone (it holds
            // the grab mod's own adjustments); if it fits last frame's, only that one frame of lag is removed. When
            // neither fits (fast flight) the older frozen-pose rebuild below takes over.
            bool trackedB = false;
            if (cfgPedTrack && t.rel.valid && rit->second.hasPrev) {
                const Pose mB = Measure(rit->second.prev, pb);
                const float devA = PoseDev(m, t.rel), devB = PoseDev(mB, t.rel);
                if (devA <= devB + 0.01f && devA < kTrackTol) {
                    t.rel = m;
                    t.rejRun = 0;
                    stats.pedTrackNow++;
                    stats.pedPlayerPost += dPlayerPre;
                    stats.pedObjPost += dObj;
                    continue;
                }
                if (devB < kTrackTol) { t.rel = mB; trackedB = true; t.rejRun = 0; stats.pedTrackPrev++; }
                else {
                    stats.pedTrackRej++;
                    // neither fits: either fast flight (lag) or the mod attached the ped differently. At low object speed
                    // it is the latter, so after a few frames accept the engine's pose as the new relative pose.
                    if (++t.rejRun >= 8 && Mag(ob.p - rit->second.prev.p) < 0.3f) {
                        t.rel = m; t.rejRun = 0;
                        stats.pedTrackNow++;
                        stats.pedPlayerPost += dPlayerPre;
                        stats.pedObjPost += dObj;
                        continue;
                    }
                }
            }
            const Pose* use = trackedB ? &t.rel
                : (t.learned.valid ? &t.learned : ((cfgGlobalPose && globalPose.valid) ? &globalPose : nullptr));
            bool assumed = false;
            if (!use && cfgPedAligned) {         // nothing learned: configured offset, ped axes aligned with the object's
                assumedPose.valid = true;
                assumedPose.pos = cfgPedOff;
                assumedPose.r = CVector(1.0f, 0.0f, 0.0f);
                assumedPose.u = CVector(0.0f, 1.0f, 0.0f);
                assumedPose.a = CVector(0.0f, 0.0f, 1.0f);
                use = &assumedPose;
                assumed = true;
            }
            if (!use) {
                stats.pedNoPose++;
                stats.pedPlayerPost += dPlayerPre;
                stats.pedObjPost += dObj;
                continue;
            }
            if (use == &globalPose) stats.pedGlobal++;
            if (assumed) stats.pedAssumed++;

            p->m_matrix->right = FromLocal(ob, use->r);
            p->m_matrix->up    = FromLocal(ob, use->u);
            p->m_matrix->at    = FromLocal(ob, use->a);
            CVector off = FromLocal(ob, use->pos);
            p->m_matrix->pos = CVector(ob.p.x + off.x, ob.p.y + off.y, ob.p.z + off.z);

            float dPlayer = Mag(p->GetPosition() - curRenderPos);
            if (dPlayer > kPedMaxDist) {         // would have been lost: undo this frame
                Restore(p, pb);
                stats.pedReverted++;
                dPlayer = Mag(p->GetPosition() - curRenderPos);
            } else {
                stats.pedRebuilt++;
                Basis fin{};
                if (Capture(p, fin)) fixedPeds[p] = fin;
            }
            if (p->m_pRwObject) { p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim(); }
            stats.pedPlayerPost += dPlayer;
            stats.pedObjPost += Mag(p->GetPosition() - ob.p);
            if (dPlayer > stats.pedPostMax) stats.pedPostMax = dPlayer;
        }
        prevObjs.swap(curObjs);
        curObjs.clear();

        // remember where each held ped ended up relative to the player (used by EarlyPlaceHeld for visibility)
        heldOffsets.clear();
        for (CPed* hp : heldNow) {
            Basis fb{};
            if (!Capture(hp, fb)) continue;
            CVector off = fb.p - curRenderPos;
            if (Mag(off) < kPedMaxDist) heldOffsets[hp] = off;
        }
    }

    // v37.1: the engine's own 04F4 placement (the same call CWorld::Process makes for every attached ped), repeated after the object chain
    // and Motion Matching have moved the object, so the actor sits on the object exactly as it is drawn.
    static void PlaceDirectRiders() {
        for (CPed* p : directRiders) {
            if (!p->m_pAttachedTo || !p->m_matrix) continue;
            Basis old{}, fin{};
            if (!Capture(p, old)) continue;
            p->PositionAttachedPed();
            if (!Capture(p, fin)) continue;
            if (Mag(fin.p - p->m_pAttachedTo->GetPosition()) > 30.0f) { Restore(p, old); continue; }     // implausible: keep what we had
            if (p->m_pRwObject) { p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim(); }
            fixedPeds[p] = fin;
            const CVector off = fin.p - curRenderPos;
            if (Mag(off) < kPedMaxDist) heldOffsets[p] = off; else heldOffsets.erase(p);
            if (!directLogged) { directLogged = true; Log("direct attach (069B + 04F4): actor placed by the engine on an object attached to the player\n"); }
        }
    }

    // ======================= coronas (data-only: rewrites CRegisteredCorona::m_vPosn) =======================
    static unsigned CoronaKey(const CRegisteredCorona& c, int i) {
        return c.m_dwId ? c.m_dwId : (0x80000000u | (unsigned)i);
    }

    static bool Moved(const Basis& a, const Basis& b) {
        return Mag(a.p - b.p) > 0.02f || Dot(a.u, b.u) < 0.99999f || Dot(a.r, b.r) < 0.99999f;
    }

    // Right after scripts: record the matrix of everything a script could have read a position from.
    static void CollectCandidates() {
        cands.clear();
        prevBasis.swap(curBasis);
        curBasis.clear();
        CPhysical* held = FindHeldRootViaTask();
        auto add = [&](CPhysical* e, bool player) {
            Basis b{};
            if (!Capture(e, b)) return;
            Cand c;
            c.e = e; c.player = player;
            c.key = player ? 0xFFFFFFFFu : (unsigned)(uintptr_t)e;
            c.s = b;
            cands.push_back(c);
            curBasis[c.key] = b;
        };
        if (CPlayerPed* p = FindPlayerPed(-1)) add(p, true);
        if (auto* pool = CPools::ms_pObjectPool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CObject* o = pool->GetAt(i);
                if (o && (o->m_pAttachedTo || (CPhysical*)o == held)) add(o, false);
            }
        stats.candCount += (unsigned)cands.size();
        if ((unsigned)cands.size() > stats.candMax) stats.candMax = (unsigned)cands.size();
    }

    // A corona whose position, expressed in a candidate's script-time frame, stays constant from frame to frame
    // was built from that candidate's matrix by a script. World-fixed coronas (street lamps...) never match.
    static void BindCoronas() {
        bindings.clear();
        nextLocal.clear();
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr || !cfgCoronas) { prevLocal.clear(); haveSnap = false; return; }
        const bool useSnap = haveSnap;
        unsigned active = 0;
        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = arr[i];
            if (!c.m_dwId && !c.m_bRegisteredThisFrame) continue;
            active++;
            if (c.m_bAttached) continue;
            // Only coronas that already existed before this frame's PreRender (i.e. registered by scripts / the update)
            // and have not been re-registered since. Street lamps and vehicle lights are registered later and stay out.
            if (useSnap && (!snapValid[i] || snapId[i] != c.m_dwId || Mag(c.m_vPosn - snapPos[i]) > 0.001f)) continue;
            const unsigned ckey = CoronaKey(c, i);
            const Cand* best = nullptr;
            CVector bestLocal;
            float bestMag = 1e9f;
            for (const Cand& cd : cands) {
                if (Mag(c.m_vPosn - cd.s.p) > cfgCoronaRadius) continue;
                CVector local = ToLocal(cd.s, c.m_vPosn - cd.s.p);
                const unsigned long long k = ((unsigned long long)ckey << 32) | cd.key;
                nextLocal[k] = local;
                auto it = prevLocal.find(k);
                if (it == prevLocal.end()) continue;
                if (Mag(local - it->second) > kLocalTol) continue;
                auto pb = prevBasis.find(cd.key);
                if (pb == prevBasis.end() || !Moved(cd.s, pb->second)) continue;   // not moving: nothing to correct
                const float m = Mag(local);
                if (m < bestMag) { bestMag = m; best = &cd; bestLocal = local; }
            }
            bool blind = false;
            if (!best && cfgCoronaBlind) {
                // No identity needed: take the nearest candidate that the engine moved after the script read its matrix.
                // Rigidly attached objects share the same frame-to-frame transform, so any of them gives the same result.
                float bestD = cfgBlindRadius;
                CPlayerPed* plr = FindPlayerPed(-1);
                for (const Cand& cd : cands) {
                    const float d = Mag(c.m_vPosn - cd.s.p);
                    if (d >= bestD) continue;
                    CPhysical* e = cd.player ? (CPhysical*)plr : cd.e;
                    if (!e || (!cd.player && !IsLiveObject(e))) continue;
                    Basis now{};
                    if (!Capture(e, now)) continue;
                    if (Mag(now.p - cd.s.p) < 0.02f && Dot(now.u, cd.s.u) > 0.99999f && Dot(now.r, cd.s.r) > 0.99999f) continue;
                    bestD = d; best = &cd; bestLocal = ToLocal(cd.s, c.m_vPosn - cd.s.p);
                }
                blind = best != nullptr;
            }
            if (best) {
                Binding b;
                b.idx = i; b.ckey = ckey; b.scriptPos = c.m_vPosn; b.local = bestLocal; b.e = best->e; b.player = best->player;
                bindings.push_back(b);
                stats.coronaBound++;
                if (blind) stats.coronaBlind++;
                if (bindLogged < 4) {
                    bindLogged++;
                    Log("  corona id %u (slot %d) bound to %s%s, local offset %.2f %.2f %.2f\n",
                        c.m_dwId, i, best->player ? "PLAYER" : "OBJECT", blind ? " (blind)" : "", bestLocal.x, bestLocal.y, bestLocal.z);
                }
            }
        }
        prevLocal.swap(nextLocal);
        haveSnap = false;
        stats.coronaActive += active;
        stats.coronaScriptN++;
    }

    // At render time (matrices final): move each bound corona to the same local offset in the new frame.
    static void ApplyCoronas() {
        if (bindings.empty()) return;
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr) { bindings.clear(); return; }

        std::unordered_set<CPhysical*> live;
        bool needLive = false;
        for (const Binding& b : bindings) if (!b.player) { needLive = true; break; }
        if (needLive)
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) { CObject* o = pool->GetAt(i); if (o) live.insert(o); }
        CPlayerPed* pl = FindPlayerPed(-1);

        for (const Binding& b : bindings) {
            CRegisteredCorona& c = arr[b.idx];
            if (CoronaKey(c, b.idx) != b.ckey) continue;
            if (Mag(c.m_vPosn - b.scriptPos) > 0.001f) { stats.coronaFresh++; continue; }   // re-registered later: already fresh
            CPhysical* e = b.player ? (CPhysical*)pl : b.e;
            if (!e) continue;
            if (!b.player && !live.count(e)) continue;
            Basis r{};
            if (!Capture(e, r)) continue;
            CVector off = FromLocal(r, b.local);
            CVector np(r.p.x + off.x, r.p.y + off.y, r.p.z + off.z);
            const float d = Mag(np - c.m_vPosn);
            if (d > kMaxStep) continue;
            c.m_vPosn = np;
            stats.coronaShifted++;
            if (d > stats.coronaMax) stats.coronaMax = d;
        }
        bindings.clear();
    }

    // ======================= Motion Matching follow (v35) =======================
    // Motion Matching never writes CPed::m_matrix: its whole-body yaw / lean / foot-IK pelvis move are applied to the skeleton
    // matrices in its own ped-render hook. A held rig, grabbed ped or grabbed vehicle is placed from the player's entity matrix or
    // from the hold task, so it stayed where the UNMODIFIED body is while the drawn body turned: that is the lag and the jitter.
    // MotionMatching.asi exports MM_GetPoseDelta (pose of every skeleton node before / after its chain). For the bone the branch hangs from,
    // "post relative to pre" is the rigid transform Motion Matching applied to it; the whole branch gets the same transform.
    // The call also makes Motion Matching process the player's pose NOW (it skips the later render hook of the same pose by itself),
    // so the result is exact for entities drawn before the player. See mm_follow.h for the maths, tools/test_mm_follow.cpp for the test.
    struct MmPoseDelta { unsigned version, size, serial; int num; int ids[64]; float pre[64 * 16]; float post[64 * 16]; };
    typedef int (__cdecl *MmGetFn)(void* ped, MmPoseDelta* out);
    // v36: MM_GetPoseDelta2 adds the yaw a playing turn clip puts on the skeleton (it is inside "pre", so pre -> post never contains it,
    // and nothing placed from the entity matrix sees it). outSize makes a layout mismatch harmless.
    struct MmPoseDelta2 { MmPoseDelta d; unsigned size2; float clipYawDeg; float visYawDeg; float spare; };
    typedef int (__cdecl *MmGet2Fn)(void* ped, void* out, unsigned outSize);
    static inline MmGetFn mmGet = nullptr;
    static inline MmGet2Fn mmGet2 = nullptr;
    // v36.2: MM_SetCarry(state) (Motion Matching v15.3.4+): "a grabbed ped / vehicle is on the player" -> Motion Matching fades its body lean / tilt / turn lag out
    typedef void (__cdecl *MmSetCarryFn)(int);
    static inline MmSetCarryFn mmSetCarry = nullptr;
    static inline int mmCarrySent = -1;
    static inline MmPoseDelta mmDelta;
    static inline float mmClipYaw = 0.0f;
    static inline bool mmGotFrame = false;          // Motion Matching processed the player's pose for this frame (set by PrepareMmPose)
    static inline unsigned mmGotFrameNo = 0xFFFFFFFFu;
    static inline bool mmTried = false, mmFaulted = false, mmWorldLogged = false, mmBoneLogged = false;
    static inline unsigned mmLastTry = 0;
    static inline std::unordered_map<CPhysical*, mmf::Space> mmSpaces;
    static inline std::unordered_map<CPhysical*, mmf::HeldSpace> mmHeldSpaces;   // v36.1: three-way engine-space estimate for hold-task roots
    static inline mmf::Frame mmPrevPost;                                          // the hand bone as Motion Matching left it last frame
    static inline int mmPrevPostNode = -1; static inline unsigned mmPrevPostFrame = 0; static inline bool mmPrevPostOk = false;

    static mmf::V3 V3of(const CVector& v) { return mmf::v3(v.x, v.y, v.z); }
    static CVector CVof(const mmf::V3& v) { return CVector(v.x, v.y, v.z); }
    static mmf::Frame ToFrame(const Basis& b) { mmf::Frame f; f.r = V3of(b.r); f.u = V3of(b.u); f.a = V3of(b.a); f.p = V3of(b.p); return f; }
    static Basis ToBasis(const mmf::Frame& f) { Basis b{}; b.r = CVof(f.r); b.u = CVof(f.u); b.a = CVof(f.a); b.p = CVof(f.p); return b; }

    static FARPROC MmExport(HMODULE m) {
        if (!m) return nullptr;
        FARPROC f = GetProcAddress(m, "MM_GetPoseDelta");
        if (!f) f = GetProcAddress(m, "_MM_GetPoseDelta");
        return f;
    }

    static FARPROC MmExport2(HMODULE m) {
        if (!m) return nullptr;
        FARPROC f = GetProcAddress(m, "MM_GetPoseDelta2");
        if (!f) f = GetProcAddress(m, "_MM_GetPoseDelta2");
        return f;
    }

    static void ResolveMm() {
        if ((mmGet || mmGet2) || mmFaulted) return;
        FARPROC f = MmExport(GetModuleHandleA(cfgMmModule));
        if (!f) f = MmExport(GetModuleHandleA("MotionMatching.asi"));
        if (!f) {                                   // renamed ASI: look at every loaded module
            HANDLE snap = CreateToolhelp32Snapshot(TH32CS_SNAPMODULE | TH32CS_SNAPMODULE32, GetCurrentProcessId());
            if (snap != INVALID_HANDLE_VALUE) {
                MODULEENTRY32 me;
                memset(&me, 0, sizeof(me));
                me.dwSize = sizeof(me);
                for (BOOL ok = Module32First(snap, &me); ok && !f; ok = Module32Next(snap, &me)) f = MmExport(me.hModule);
                CloseHandle(snap);
            }
        }
        if (f) {
            mmGet = reinterpret_cast<MmGetFn>(f);
            HMODULE owner = nullptr;
            GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)f, &owner);
            if (FARPROC f2 = MmExport2(owner)) mmGet2 = reinterpret_cast<MmGet2Fn>(f2);
            if (owner) {                                // v36.2: the carry export (same module)
                FARPROC f3 = GetProcAddress(owner, "MM_SetCarry");
                if (!f3) f3 = GetProcAddress(owner, "_MM_SetCarry");
                if (f3) mmSetCarry = reinterpret_cast<MmSetCarryFn>(f3);
            }
            Log("Motion Matching export MM_GetPoseDelta found%s: grabbed entities, held objects and bone coronas follow its body pose\n", mmGet2 ? " (+ clip yaw, v2)" : " (v1 only: no turn-clip yaw)");
            Log("Motion Matching export MM_SetCarry %s\n", mmSetCarry ? "found: while a ped / vehicle is grabbed, Motion Matching fades its body lean / tilt / turn lag out (no drift, no swing)"
                                                                   : "NOT found: update MotionMatching.asi to v15.3.4 or newer (until then a grabbed ped can drift / swing with the body lean)");
        }
    }

    static bool CallMm(void* ped) {
        mmClipYaw = 0.0f;
#ifdef _MSC_VER
        __try {
            if (mmGet2) {
                MmPoseDelta2 d2; memset(&d2, 0, sizeof(d2));
                if (!mmGet2(ped, &d2, (unsigned)sizeof(d2))) return false;
                mmDelta = d2.d;
                if (cfgMmClip && d2.size2 == sizeof(d2) && fabsf(d2.clipYawDeg) < 360.0f) mmClipYaw = d2.clipYawDeg;
                return true;
            }
            return mmGet(ped, &mmDelta) != 0;
        }
        __except (EXCEPTION_EXECUTE_HANDLER) { mmFaulted = true; return false; }
#else
        return mmGet(ped, &mmDelta) != 0;
#endif
    }

    // v36.2: tells Motion Matching (v15.3.4+) every frame whether a grabbed ped / vehicle is on the player. While it is, Motion Matching fades every
    // body effect that moves the skeleton (speed lean, roll / pitch, sprint drop, feet lean, A / D + mouse yaw, display-yaw lag) out, so the skeleton
    // the engine placed the grabbed thing from and the skeleton that is drawn are the same. Estimating what the engine saw (raw / previous / final
    // bone) can never be exact at SpeedLeanDeg 22 + roll 20 + hip / torso yaw: it showed as the grabbed ped drifting forward while sprinting and
    // swinging sideways on A / D / mouse. Motion Matching ignores a state older than ~0.3 s: the call is repeated every frame, nothing stays stuck.
    // v37: state is a bit mask: 1 = grabbed ped / vehicle, 2 = heat vision rig / beam. Any bit = the same calm.
    static void SendMmCarry(int want) {
        if (!mmSetCarry) return;
        if (!want && mmCarrySent <= 0) { mmCarrySent = 0; return; }       // nothing to cancel
#ifdef _MSC_VER
        __try { mmSetCarry(want); }
        __except (EXCEPTION_EXECUTE_HANDLER) { mmSetCarry = nullptr; Log("Motion Matching MM_SetCarry faulted: carry calm DISABLED\n"); return; }
#else
        mmSetCarry(want);
#endif
        if (want) stats.mmCarry++;
        if (want != (mmCarrySent > 0 ? mmCarrySent : 0))
            Log("Motion Matching carry calm %s (grabbed %d, heat vision %d)\n", want ? "ON: body lean / tilt / turn lag fade out" : "OFF",
                (want & 1) != 0, (want & 2) != 0);
        mmCarrySent = want;
    }

    // v37: is a heat vision rig (helper objects, model 3106) on the player: attached to him, or a rig of attached objects right next to him.
    static bool HeatVisionOn(CPlayerPed* pl) {
        auto* pool = CPools::ms_pObjectPool;
        if (!pool || !pl) return false;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CObject* o = pool->GetAt(i);
            if (!o || o->m_nModelIndex != cfgHeatModel || !o->m_pAttachedTo) continue;
            CPhysical* top = TopOf(o);
            if (top == (CPhysical*)pl) return true;
            if (top && top->m_nType == ENTITY_TYPE_OBJECT && Mag(top->GetPosition() - pl->GetPosition()) < 5.0f) return true;
        }
        return false;
    }

    // Runs ONCE per frame, first thing at render time, before anything reads the player's bones (bone coronas) or the follow runs.
    // 1. the skin matrices are refreshed here (the glow-eye code used to do it later, AFTER Motion Matching had processed the pose, which threw
    //    Motion Matching's lean / IK away and made it process the pose a second time = jitter);
    // 2. Motion Matching processes the player's pose now (its own render hook skips a pose it already handled);
    // 3. every later read (GetTransformedBonePosition without refresh, the exported pre / post) sees the pose that will really be drawn.
    static void PrepareMmPose() {
        mmGotFrame = false;
        if (!cfgMmFollow || mmFaulted) return;
        CPlayerPed* pl = FindPlayerPed(-1);
        if (!pl || !pl->m_pRwObject) return;
        const unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (!(mmGet || mmGet2)) {
            if (mmTried && f - mmLastTry < 300) return;
            mmTried = true; mmLastTry = f;
            ResolveMm();
            if (!(mmGet || mmGet2)) return;
        }
        if (cfgGlowEye && !eyeDisabled && eyeSnapTaken) {         // the refresh the bone coronas need, done BEFORE Motion Matching
            CVector t(0.0f, 0.0f, 0.0f);
            SafeBonePos(pl, t, 1u, true);
        }
        mmGotFrame = CallMm(pl);
        mmGotFrameNo = f;
        if (mmFaulted) { mmGet = nullptr; mmGet2 = nullptr; mmGotFrame = false; Log("Motion Matching follow DISABLED: MM_GetPoseDelta faulted\n"); }
    }

    // What this plugin did to an entity last frame must not survive into this one: if the engine did not rewrite the matrix (it only moves
    // some entities, never all of their rotation), the correction would be applied on top of the previous correction every frame.
    struct MmApplied { Basis pre, fin; };
    static inline std::unordered_map<CPhysical*, MmApplied> mmApplied;
    static void UndoMmApplied() {
        if (mmApplied.empty()) return;
        std::unordered_set<CPhysical*> live;
        if (auto* pp = CPools::ms_pPedPool) for (int i = 0; i < pp->m_nSize; ++i) if (CPed* e = pp->GetAt(i)) live.insert(e);
        if (auto* vp = CPools::ms_pVehiclePool) for (int i = 0; i < vp->m_nSize; ++i) if (CVehicle* e = vp->GetAt(i)) live.insert(e);
        if (auto* op = CPools::ms_pObjectPool) for (int i = 0; i < op->m_nSize; ++i) if (CObject* e = op->GetAt(i)) live.insert(e);
        for (auto& kv : mmApplied) {
            if (!live.count(kv.first)) continue;
            Basis cur{};
            if (!Capture(kv.first, cur)) continue;
            if (!Differs(cur, kv.second.fin)) Restore(kv.first, kv.second.pre);     // the engine left our result as it was: take the correction back
        }
        mmApplied.clear();
    }

    // Hierarchy node id of the bone the hold task puts the object on (ePedNode index -> that bone's node id), or -1.
    static int HeldBoneNode() {
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p || !p->m_pIntelligence) return -1;
        CTaskSimpleHoldEntity* t = p->m_pIntelligence->GetTaskHold(false);
        if (!t) t = p->m_pIntelligence->GetTaskHold(true);
        int bone = -1;
        if (t && t->m_pEntityToHold) bone = t->m_nBoneFrameId;
        else keep070::PlayerRoot(&bone);
        if (bone < 0 || bone >= 19) return -1;
        AnimBlendFrameData* bf = p->m_apBones[bone];
        return bf ? (int)bf->m_nNodeId : -1;
    }

    // The entity directly below the player (or the held root) that e hangs from; null when it hangs from neither.
    static CPhysical* BranchRootOf(CPhysical* e, CPhysical* player, CPhysical* held) {
        for (int d = 0; e && d < kMaxDepth; ++d) {
            CPhysical* par = e->m_pAttachedTo;
            if (par && par == player) return e;
            if (e == held) return e;
            e = par;
        }
        return nullptr;
    }

    static bool MmBoneFrames(int node, mmf::Frame& o, mmf::Frame& n) {
        int idx = -1;
        for (int i = 0; i < mmDelta.num; ++i) if (mmDelta.ids[i] == node) { idx = i; break; }
        if (idx < 0) return false;
        if (!mmf::frameFromMatrix(mmDelta.pre + idx * 16, o) || !mmf::frameFromMatrix(mmDelta.post + idx * 16, n)) return false;
        if (!cfgMmTrans) n.p = o.p;                 // rotation only, about the bone's own origin
        return true;
    }

    static void ApplyMmDelta(CPhysical* e, const mmf::Frame& o, const mmf::Frame& n, bool clip, const mmf::Frame& co, const mmf::Frame& cn) {
        Basis b{};
        if (!Capture(e, b)) return;
        mmf::Frame fr = ToFrame(b);
        if (clip) fr = mmf::rebaseFrame(fr, co, cn);          // the turn clip's yaw first (entity pose has none) ...
        mmf::Frame moved = mmf::rebaseFrame(fr, o, n);        // ... then what Motion Matching did to the pose that contains it
        const Basis nb = ToBasis(moved);
        mmApplied[e] = MmApplied{ b, nb };
        Restore(e, nb);
        if (e->m_pRwObject) {
            e->UpdateRwMatrix(); e->UpdateRwFrame();
            if (e->m_nType == ENTITY_TYPE_PED) static_cast<CPed*>(e)->UpdateRpHAnim();
        }
        if (e->m_nType == ENTITY_TYPE_VEHICLE && cfgOccupants) MoveOccupants(static_cast<CVehicle*>(e), b, nb);
        if (e->m_nType == ENTITY_TYPE_PED) {        // later render passes and the early placement must use the corrected pose
            CPed* hp = static_cast<CPed*>(e);
            if (heldNow.count(hp)) {
                fixedPeds[hp] = nb;
                const CVector off = nb.p - curRenderPos;
                if (Mag(off) < kPedMaxDist) heldOffsets[hp] = off;
            }
        }
        stats.mmMoved++;
    }

    static void FollowMotionMatching() {
        if (!cfgMmFollow || mmFaulted) return;
        CPlayerPed* pl = FindPlayerPed(-1);
        if (!pl || !pl->m_matrix || !pl->m_pRwObject) return;

        // 1. which branches carry something grabbed (a ped or a vehicle somewhere below them)?
        CPhysical* held = FindHeldRootViaTask();
        if (!held) held = cachedRoot;
        std::unordered_set<CPhysical*> branches, rigid;     // rigid = carries a ped / vehicle (= something is grabbed)
        auto* peds = CPools::ms_pPedPool;
        auto* vehs = CPools::ms_pVehiclePool;
        auto* objs = CPools::ms_pObjectPool;
        if (peds) for (int i = 0; i < peds->m_nSize; ++i) {
            CPed* p = peds->GetAt(i);
            if (p && p != pl && p->m_pAttachedTo) if (CPhysical* b = BranchRootOf(p, pl, held)) { branches.insert(b); rigid.insert(b); }
        }
        if (vehs) for (int i = 0; i < vehs->m_nSize; ++i) {
            CVehicle* v = vehs->GetAt(i);
            if (v && v->m_pAttachedTo) if (CPhysical* b = BranchRootOf(v, pl, held)) { branches.insert(b); rigid.insert(b); }
        }
        if (cfgMmAll && objs) for (int i = 0; i < objs->m_nSize; ++i) {
            CObject* o = objs->GetAt(i);
            if (o && o->m_pAttachedTo) if (CPhysical* b = BranchRootOf(o, pl, held)) branches.insert(b);
        }
        // v36.2 / v37: grabbed ped / vehicle or heat vision: Motion Matching stops leaning / tilting / lagging the body
        int calm = 0;
        if (!rigid.empty() && cfgMmCarry) calm |= 1;
        if (!propRoots.empty()) calm |= 1;                          // v37.2: GrabObj / GrabMS hold something (their own switches)
        if (cfgCalmHeat && HeatVisionOn(pl)) calm |= 2;
        SendMmCarry(calm);
        if (branches.empty()) { mmSpaces.clear(); mmHeldSpaces.clear(); mmPrevPostOk = false; return; }
        stats.mmFrames++;

        // 2. Motion Matching's pose change of this frame (fetched once, early, by PrepareMmPose)
        const unsigned f = (unsigned)CTimer::m_FrameCounter;
        const bool got = mmGotFrame && mmGotFrameNo == f;
        if (!got || mmDelta.version != 1 || mmDelta.size != sizeof(MmPoseDelta) || mmDelta.num < 1 || mmDelta.num > 64) { stats.mmNoDelta++; return; }

        // 3. per branch: bone, engine space, transform
        struct Todo { mmf::Frame o, n, co, cn; bool clip = false; };
        std::unordered_map<CPhysical*, Todo> todo;
        const int heldNode = HeldBoneNode();
        const CVector plPos = pl->GetPosition();
        for (CPhysical* root : branches) {
            // v36: the object in the hand (hold task) is placed from the HAND bone even when the engine also records it as attached to the
            // player; everything else hangs from the player's entity matrix (pelvis; the clip yaw is missing there too).
            const bool isHeldRoot = heldNode >= 0 && (root == held || root->m_pAttachedTo != (CPhysical*)pl);
            const bool viaPlayer = !isHeldRoot;
            const int node = isHeldRoot ? heldNode : cfgMmBone;
            Todo td;
            if (!MmBoneFrames(node, td.o, td.n)) {
                stats.mmBadBone++;
                if (!mmBoneLogged) { mmBoneLogged = true; Log("Motion Matching follow: bone node id %d not found (or bad matrix) in the exported pose\n", node); }
                continue;
            }
            // The exported matrices must be world space: the bone has to be near the player.
            if (Mag(CVof(td.o.p) - plPos) > 6.0f) {
                stats.mmNotWorld++;
                if (!mmWorldLogged) { mmWorldLogged = true; Log("Motion Matching follow: bone %d is %.1f m from the player: matrices are not world space, branch left alone\n", node, Mag(CVof(td.o.p) - plPos)); }
                continue;
            }
            Basis rb{};
            if (!Capture(root, rb)) continue;
            // The engine places everything from the entity matrix / hold task, i.e. from the skeleton BEFORE Motion Matching: always "raw".
            // (The old per-branch guess flipped on noise whenever foot IK moved the pelvis, and a "post" verdict left the branch uncorrected.)
            const bool autoRaw = mmf::decide(mmSpaces[root], td.o, td.n, ToFrame(rb));
            bool useRaw = cfgMmAuto ? autoRaw : true;
            mmf::Frame heldPre = td.o;                          // the "before" frame of the winning hypothesis (v36.1)
            if (isHeldRoot) {
                // A hold-task root is placed from the hand bone. Which version of the bone is measured, not assumed (see mmf::decideHeld).
                mmf::Frame cand[3] = { td.o, td.o, td.n };
                bool ok[3] = { true, false, true };
                if (mmPrevPostOk && mmPrevPostNode == node && f - mmPrevPostFrame <= 2) { cand[1] = mmPrevPost; ok[1] = true; }
                const int ch = mmf::decideHeld(mmHeldSpaces[root], cand, ok, ToFrame(rb));
                if (ch == 2) useRaw = false;                    // already placed from the final hand: leave it alone
                else { useRaw = true; heldPre = cand[ch]; }
            }
            const float ang = mmf::angleDeg(td.o, td.n), sh = mmf::shift(td.o, td.n);
            if (ang > stats.mmMaxAng) stats.mmMaxAng = ang;
            if (sh > stats.mmMaxShift) stats.mmMaxShift = sh;
            if (useRaw) stats.mmRaw++; else stats.mmPost++;
            if (!useRaw) continue;                  // the engine already placed it relative to the modified bone
            if (ang < 0.05f && sh < 0.001f && fabsf(mmClipYaw) < 0.05f) { stats.mmIdentity++; continue; }
            if (sh > 2.0f) continue;                // implausible (cut-scene model, teleport): leave alone
            td.o = heldPre;
            if (viaPlayer && cfgMmClip && fabsf(mmClipYaw) > 0.05f) {
                td.clip = true;
                td.co = mmf::yawIdentity(td.o.p);
                td.cn = mmf::yawFrame(td.o.p, mmClipYaw);
            }
            todo[root] = td;
        }
        if (mmSpaces.size() > 64) mmSpaces.clear();
        if (mmHeldSpaces.size() > 64) mmHeldSpaces.clear();
        if (heldNode >= 0) {                                   // remembered for next frame's "bone as Motion Matching left it" hypothesis
            mmf::Frame ho, hn;
            if (MmBoneFrames(heldNode, ho, hn)) { mmPrevPost = hn; mmPrevPostNode = heldNode; mmPrevPostFrame = f; mmPrevPostOk = true; }
        }
        if (todo.empty()) return;

        // 4. the same rigid transform for everything in those branches (order does not matter)
        if (peds) for (int i = 0; i < peds->m_nSize; ++i) {
            CPed* p = peds->GetAt(i);
            if (!p || p == pl || !p->m_pAttachedTo || directRiders.count(p)) continue;   // riders are placed from the moved object
            auto it = todo.find(BranchRootOf(p, pl, held));
            if (it != todo.end()) ApplyMmDelta(p, it->second.o, it->second.n, it->second.clip, it->second.co, it->second.cn);
        }
        if (vehs) for (int i = 0; i < vehs->m_nSize; ++i) {
            CVehicle* v = vehs->GetAt(i);
            if (!v || !v->m_pAttachedTo) continue;
            auto it = todo.find(BranchRootOf(v, pl, held));
            if (it != todo.end()) ApplyMmDelta(v, it->second.o, it->second.n, it->second.clip, it->second.co, it->second.cn);
        }
        if (objs) for (int i = 0; i < objs->m_nSize; ++i) {
            CObject* o = objs->GetAt(i);
            if (!o || (!o->m_pAttachedTo && (CPhysical*)o != held) || propKids.count(o)) continue;
            auto it = todo.find(BranchRootOf(o, pl, held));
            if (it != todo.end()) ApplyMmDelta(o, it->second.o, it->second.n, it->second.clip, it->second.co, it->second.cn);
        }
    }

    // ======================= frame driver =======================
    static void OnScripts() {
        const double t0 = NowMs();
        CollectCandidates();   // script-time matrices; coronas are bound to them later, once this frame's registrations exist
        SnapshotBones();       // script-time skeleton of the player, for bone-attached coronas
        stats.scriptMs += NowMs() - t0; stats.scriptN++;
    }

    // After the game's own update, before the visibility scan. The held ped is still where the engine's lagging
    // attachment left it, which at high speed is outside the view, so the game culls it and the render-time fix
    // never runs. Put it back near the player (same offset as last frame's final pose) so visibility is judged
    // at roughly the right place. The exact pose is still rebuilt at render time.
    static void EarlyPlaceHeld() {
        stats.hookCalls++;
        visPrev.swap(visCur);
        visCur.clear();
        engineBasis.clear();
        if (!cfgGrabbedPed || !cfgEarlyHook || heldOffsets.empty()) return;
        CPlayerPed* pl = FindPlayerPed(-1);
        auto* pool = CPools::ms_pPedPool;
        if (!pl || !pool) return;
        const CVector pp = pl->GetPosition();
        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || !p->m_matrix || !p->m_pAttachedTo) continue;
            auto it = heldOffsets.find(p);
            if (it == heldOffsets.end()) continue;
            { Basis eb{}; if (Capture(p, eb)) engineBasis[p] = eb; }
            p->m_matrix->pos = CVector(pp.x + it->second.x, pp.y + it->second.y, pp.z + it->second.z);
            // The world-sector lists the visibility scan walks still hold the ped where the engine left it (one
            // frame behind). At very high speed that sector is already out of view, so the ped is never even
            // considered. Re-register it at the corrected position.
            if (cfgEarlySector) p->RemoveAndAdd();
            {
                const CMatrix& cm = TheCamera.m_mCameraMatrix;
                const CVector d = p->GetPosition() - cm.pos;
                VisInfo vi;
                vi.dist = Mag(d);
                vi.cosA = vi.dist > 0.001f ? Dot(d, cm.up) / vi.dist : 1.0f;
                // CEntity::m_nFlags sits right after m_pRwObject; bit 7 is "is visible". Read raw: this SDK build names no such member.
                unsigned* flags = reinterpret_cast<unsigned*>(reinterpret_cast<char*>(&p->m_pRwObject) + sizeof(void*));
                vi.vis = (*flags & 0x80u) != 0;
                if (!vi.vis && cfgForceVisible) {      // log showed every skipped frame had this flag cleared: the game never queues the ped
                    *flags |= 0x80u;
                    stats.pedForcedVisible++;
                }
                visCur[p] = vi;
            }
            stats.pedEarly++;
        }
    }

    // gameProcessEvent never fired here and processScriptsEvent runs before the world update (the engine overwrites
    // anything placed there), so the early placement needs the point right before the visibility scan. That is the
    // single call to CRenderer::ConstructRenderList inside the game's main loop. It is located by scanning for a
    // CALL whose target is exactly that function and is only redirected if exactly one such call is found.
    // Taken right before PreRender: at this point the corona list holds only what scripts and the game update registered.
    static void SnapshotCoronas() {
        haveSnap = false;
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (!arr || !cfgCoronas) return;
        unsigned nFlag = 0, nId = 0;
        for (int i = 0; i < kMaxCoronas; ++i) {
            if (arr[i].m_bRegisteredThisFrame) nFlag++;
            if (arr[i].m_dwId) nId++;
        }
        // Normally the "registered this frame" flag marks what scripts registered. If the game already cleared it by
        // now (flag count 0) but coronas exist, fall back to every live corona.
        const bool byFlag = nFlag > 0;
        unsigned n = 0;
        for (int i = 0; i < kMaxCoronas; ++i) {
            const CRegisteredCorona& c = arr[i];
            snapValid[i] = byFlag ? (c.m_bRegisteredThisFrame != 0) : (c.m_dwId != 0);
            if (snapValid[i]) { snapId[i] = c.m_dwId; snapPos[i] = c.m_vPosn; n++; }
        }
        haveSnap = true;
        stats.coronaSnapSum += n;
        stats.coronaSnapIdSum += nId;
    }

    static void __cdecl ConstructRenderListHook() {
        cr::recording = false;        // the script / game-update registrations of this frame are complete
        SnapshotCoronas();
        EarlyPlaceProps(); EarlyPlaceHeld();
        keep::EarlyPlace();
        keep070::EarlyPlace();
        CRenderer::ConstructRenderList();
    }

    static bool InstallEarlyHook() {
        const unsigned target = 0x5556E0;                     // CRenderer::ConstructRenderList (GTA SA 1.0 US)
        unsigned hits = 0, where = 0;
        for (unsigned a = 0x53E800; a < 0x53EC40; ++a) {
            if (*(const unsigned char*)a != 0xE8) continue;
            const int rel = *(const int*)(a + 1);
            if ((unsigned)(a + 5 + rel) == target) { where = a; hits++; }
        }
        if (hits != 1) { Log("early hook NOT installed: found %u candidate calls (expected 1)\n", hits); return false; }
        plugin::patch::RedirectCall(where, ConstructRenderListHook);
        Log("early hook installed at 0x%X\n", where);
        return true;
    }

    // Finds every direct call to CCoronas::RegisterCorona in the game's code sections and routes it through cr::Thunk.
    static bool InstallCoronaHook() {
        const unsigned target = 0x6FC580;
        HMODULE exe = GetModuleHandleA(nullptr);
        const IMAGE_DOS_HEADER* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(exe);
        const IMAGE_NT_HEADERS* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(reinterpret_cast<const char*>(exe) + dos->e_lfanew);
        const IMAGE_SECTION_HEADER* sec = IMAGE_FIRST_SECTION(nt);
        std::vector<unsigned> sites;
        for (unsigned si = 0; si < nt->FileHeader.NumberOfSections; ++si) {
            if (!(sec[si].Characteristics & IMAGE_SCN_CNT_CODE)) continue;
            const unsigned start = (unsigned)exe + sec[si].VirtualAddress;
            const unsigned size = sec[si].Misc.VirtualSize;
            for (unsigned a = start; a + 5 <= start + size; ++a) {
                if (*(const unsigned char*)a != 0xE8) continue;
                const int rel = *(const int*)(a + 1);
                if ((unsigned)(a + 5 + rel) == target) sites.push_back(a);
            }
        }
        if (sites.empty() || sites.size() > 400) { Log("corona hook NOT installed: %u call sites found\n", (unsigned)sites.size()); return false; }
        for (unsigned a : sites) plugin::patch::RedirectCall(a, cr::Thunk);
        Log("corona hook installed on %u call sites\n", (unsigned)sites.size());
        cr::hooked = true;
        return true;
    }

    // ======================= particles on the player's bones (v37.5) =======================
    // The player's matrix and skeleton matrix array, or false.
    static bool PlayerSkeleton(const fxb::Mat*& player, const fxb::Mat*& bones, int& num) {
        CPlayerPed* pl = FindPlayerPed(-1);
        if (!pl || !pl->m_matrix || !pl->m_pRwObject) return false;
        struct Hier { int flags; int numNodes; const fxb::Mat* matrices; };        // start of RpHAnimHierarchy
        typedef Hier* (__cdecl *GetHierFn)(void* clump);
        const Hier* h = reinterpret_cast<GetHierFn>((uintptr_t)0x734A40)(pl->m_pRwObject);   // GetAnimHierarchyFromSkinClump
        if (!h || !h->matrices) return false;
        player = reinterpret_cast<const fxb::Mat*>(pl->m_matrix);
        bones = h->matrices; num = h->numNodes;
        return true;
    }

    static void RecordParticleBones() {
        const fxb::Mat* m; const fxb::Mat* b; int n;
        if (cfgParticleBone && PlayerSkeleton(m, b, n)) fxBone.record(*m, b, n);
        else fxBone.reset();
    }

    // Replaces the game's call to Fx_c::Update (thiscall, expressed as fastcall with an unused edx).
    static void __fastcall FxUpdateHook(void* fx, void*, void* camera, float timeDelta) {
        const fxb::List& systems = *reinterpret_cast<const fxb::List*>(0xA9AE80 + 0xC);   // g_fxMan.m_fxSystemList
        const fxb::Mat* m; const fxb::Mat* b; int n;
        if (cfgParticleBone && PlayerSkeleton(m, b, n)) {
            const int moved = fxBone.begin(systems, *m, b, n);
            fxBoneCount += (unsigned)moved;
            if (moved && !fxBoneLogged) { fxBoneLogged = true; Log("particle bone fix active: %d system(s) on the player's bones\n", moved); }
        }
        fxw::flush();            // held script effects: the player has moved now, and this frame's particles are not built yet
        fxblood::flush();
        typedef void (__thiscall *FxUpdateFn)(void*, void*, float);
        reinterpret_cast<FxUpdateFn>((uintptr_t)0x49E640)(fx, camera, timeDelta);
        fxBone.end(systems);
    }

    static bool InstallParticleHook() {
        const unsigned target = 0x49E640;                     // Fx_c::Update (GTA SA 1.0 US)
        unsigned hits = 0, where = 0;
        for (unsigned a = 0x53BEE0; a < 0x53C300; ++a) {      // inside CGame::Process
            if (*(const unsigned char*)a != 0xE8) continue;
            const int rel = *(const int*)(a + 1);
            if ((unsigned)(a + 5 + rel) == target) { where = a; hits++; }
        }
        if (hits != 1) { Log("particle hook NOT installed: found %u candidate calls (expected 1)\n", hits); return false; }
        plugin::patch::RedirectCall(where, FxUpdateHook);
        Log("particle hook installed at 0x%X\n", where);
        return true;
    }

    // ======================= script effects at world coordinates (v37.6, fx_world.h) =======================
    static const fxb::Mat* PlayerMat() {
        CPlayerPed* pl = FindPlayerPed(-1);
        return pl && pl->m_matrix ? reinterpret_cast<const fxb::Mat*>(pl->m_matrix) : nullptr;
    }

    static void __cdecl ScriptsProcessHook() {
        fxw::count = 0; fxblood::count = 0;
        fxw::inScripts = true;
        reinterpret_cast<void (__cdecl*)()>((uintptr_t)0x46A000)();     // CTheScripts::Process
        fxw::inScripts = false;
    }

    static std::vector<unsigned> CallSites(unsigned target) {
        std::vector<unsigned> sites;
        const char* exe = reinterpret_cast<const char*>(GetModuleHandleA(nullptr));
        const IMAGE_NT_HEADERS* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(exe + reinterpret_cast<const IMAGE_DOS_HEADER*>(exe)->e_lfanew);
        const IMAGE_SECTION_HEADER* sec = IMAGE_FIRST_SECTION(nt);
        for (unsigned si = 0; si < nt->FileHeader.NumberOfSections; ++si) {
            if (!(sec[si].Characteristics & IMAGE_SCN_CNT_CODE)) continue;
            const unsigned start = (unsigned)exe + sec[si].VirtualAddress;
            for (unsigned a = start; a + 5 <= start + sec[si].Misc.VirtualSize; ++a)
                if (*(const unsigned char*)a == 0xE8 && (unsigned)(a + 5 + *(const int*)(a + 1)) == target) sites.push_back(a);
        }
        return sites;
    }

    template <typename F> static void RedirectAll(const char* name, unsigned target, F thunk) {
        const std::vector<unsigned> sites = CallSites(target);
        for (unsigned a : sites) plugin::patch::RedirectCall(a, thunk);
        Log("world effect hook: %s on %u call sites\n", name, (unsigned)sites.size());
    }

    // Effects are only held back when the point that releases them (the particle hook) is in place.
    static void InstallWorldFxHooks() {
        unsigned hits = 0, where = 0;
        for (unsigned a = 0x53BEE0; a < 0x53C300; ++a)
            if (*(const unsigned char*)a == 0xE8 && (unsigned)(a + 5 + *(const int*)(a + 1)) == 0x46A000) { where = a; hits++; }
        if (hits != 1) { Log("world effect fix NOT installed: found %u script process calls (expected 1)\n", hits); return; }
        fxw::getPlayer = &PlayerMat;
        plugin::patch::RedirectCall(where, ScriptsProcessHook);
        RedirectAll("light (09E5)",  0x7000E0, fxw::LightThunk);
        RedirectAll("shadow (016F)", 0x707930, fxw::ShadowThunk);
        RedirectAll("sparks (08EB)", 0x49F040, fxw::SparksThunk);
        RedirectAll("smoke (095C)",  0x4AA440, fxw::SmokeThunk);
        RedirectAll("blood (09B8)",  0x49EB00, fxblood::Thunk);
    }

    // ======================= bone-attached coronas (glow eyes) =======================
    // A script that builds a corona from a ped bone (CPed::GetTransformedBonePosition through 0AA6, offset in bone space, no
    // skin update) reads the skeleton exactly as it was left by last frame's render. When the head turns relative to the body
    // the corona's offset stops being constant in the player's frame, no candidate has a streak any more, and the corona is
    // left where the script put it, one frame behind the drawn head. That is the occasional rotation jitter.
    // Fix: right after scripts the player's bones are snapshotted (the skeleton the script just read). At render time a
    // corona that keeps a constant offset in ONE bone's frame is rebuilt from that bone's current pose.
    // Only coronas near the player that no attached-object candidate claims are touched (the heat vision rig is never
    // affected: its coronas always have an object streak), and any doubt falls back to the code path that existed before.
    static constexpr int   kEyeBoneCount = 20;
    static constexpr float kEyeRange     = 3.0f;      // only coronas this close to the player are considered
    static constexpr float kEyeMaxLocal  = 1.5f;      // ... and only when this close to the bone origin
    static constexpr float kEyeTol       = 0.005f;    // offset in the bone's frame must stay constant within this (metres)
    static inline const int kEyeBones[kEyeBoneCount] = { 1, 2, 3, 4, 5, 6, 7, 8, 21, 22, 23, 24, 25, 26, 31, 32, 33, 34, 35, 36 };

    struct BoneBasis { bool ok; CVector o, x, y, z; };   // statics: zero-initialised, so ok starts false
    struct EyeLocal  { CVector local; int streak = 0; };
    typedef void* (__thiscall *BoneXformFn)(void* ped, void* inOutPos, unsigned boneId, int updateSkin);   // CPed::GetTransformedBonePosition (0x5E01C0)
    static inline BoneBasis boneS[kEyeBoneCount], boneN[kEyeBoneCount];     // script-time (stale) and render-time skeleton
    static inline bool boneNTried[kEyeBoneCount] = {}, boneNOk[kEyeBoneCount] = {};
    static inline bool eyeSnapTaken = false, eyeDisabled = false, skinRefreshed = false;
    static inline int  eyeNeed = 0;                                          // frames left in which snapshots are taken
    static inline std::unordered_map<unsigned long long, EyeLocal> eyePrev, eyeCur;
    static inline std::unordered_map<unsigned, unsigned> eyeSticky;          // corona id -> last frame it was rebuilt from a bone

    static bool SafeBonePos(CPed* p, CVector& v, unsigned bone, bool update) {
        BoneXformFn fn = reinterpret_cast<BoneXformFn>((uintptr_t)0x5E01C0);
#ifdef _MSC_VER
        __try { fn(p, &v, bone, update ? 1 : 0); return true; }
        __except (EXCEPTION_EXECUTE_HANDLER) { eyeDisabled = true; return false; }
#else
        fn(p, &v, bone, update ? 1 : 0);
        return true;
#endif
    }

    // The bone's frame as an affine map: world = o + local.x * x + local.y * y + local.z * z. Measured through the same engine
    // call the script used, so it is exact whatever that function does internally.
    static bool ReadBoneBasis(CPed* p, unsigned bone, BoneBasis& out) {
        out.ok = false;
        CVector o(0.0f, 0.0f, 0.0f), x(1.0f, 0.0f, 0.0f), y(0.0f, 1.0f, 0.0f), z(0.0f, 0.0f, 1.0f);
        if (!SafeBonePos(p, o, bone, false) || !SafeBonePos(p, x, bone, false) ||
            !SafeBonePos(p, y, bone, false) || !SafeBonePos(p, z, bone, false)) return false;
        out.o = o;
        out.x = CVector(x.x - o.x, x.y - o.y, x.z - o.z);
        out.y = CVector(y.x - o.x, y.y - o.y, y.z - o.z);
        out.z = CVector(z.x - o.x, z.y - o.y, z.z - o.z);
        out.ok = true;
        return true;
    }

    static bool SolveLocal(const BoneBasis& b, const CVector& P, CVector& out) {
        const CVector d(P.x - b.o.x, P.y - b.o.y, P.z - b.o.z);
        const CVector cyz = Cross(b.y, b.z), czx = Cross(b.z, b.x), cxy = Cross(b.x, b.y);
        const float det = Dot(b.x, cyz);
        if (fabsf(det) < 1e-4f) return false;
        out = CVector(Dot(d, cyz) / det, Dot(d, czx) / det, Dot(d, cxy) / det);
        return true;
    }

    static CVector FromBone(const BoneBasis& b, const CVector& l) {
        return CVector(b.o.x + l.x * b.x.x + l.y * b.y.x + l.z * b.z.x,
                       b.o.y + l.x * b.x.y + l.y * b.y.y + l.z * b.z.y,
                       b.o.z + l.x * b.x.z + l.y * b.y.z + l.z * b.z.z);
    }

    // Right after scripts: the skeleton the scripts just read. Only while coronas were seen near the player recently.
    static void SnapshotBones() {
        eyeSnapTaken = false;
        if (!cfgGlowEye || eyeDisabled || eyeNeed <= 0) return;
        eyeNeed--;
        CPlayerPed* pl = FindPlayerPed(-1);
        if (!pl || !pl->m_pRwObject) return;
        for (int i = 0; i < kEyeBoneCount; ++i) ReadBoneBasis(pl, (unsigned)kEyeBones[i], boneS[i]);
        if (eyeDisabled) { Log("glow eye bone rebase disabled: bone read faulted\n"); return; }
        eyeSnapTaken = true;
        stats.eyeSnap++;
    }

    // Render time: the bone's current pose (the skin matrices are refreshed once, by the engine's own call).
    static bool NowBone(CPlayerPed* pl, int bi) {
        if (boneNTried[bi]) return boneNOk[bi];
        boneNTried[bi] = true;
        if (mmGotFrame && mmGotFrameNo == (unsigned)CTimer::m_FrameCounter) skinRefreshed = true;   // PrepareMmPose already refreshed, then Motion Matching processed: a refresh now would undo its lean / IK
        if (!skinRefreshed) {
            skinRefreshed = true;
            CVector t(0.0f, 0.0f, 0.0f);
            SafeBonePos(pl, t, (unsigned)kEyeBones[bi], true);
            if (eyeDisabled) { Log("glow eye bone rebase disabled: skin refresh faulted\n"); return false; }
        }
        boneNOk[bi] = ReadBoneBasis(pl, (unsigned)kEyeBones[bi], boneN[bi]) && !eyeDisabled;
        return boneNOk[bi];
    }

    // Returns true when the registration was replayed from a bone; false leaves it to the normal path.
    static bool EyeBoneCorona(const cr::Rec& r, const CVector& pos, CPlayerPed* pl, bool playerMoved, unsigned frame) {
        const unsigned id = r.a[0];
        int bb = -1, bs = 0;
        float bm = 1e9f;
        CVector bLocal(0.0f, 0.0f, 0.0f);
        for (int bi = 0; bi < kEyeBoneCount; ++bi) {
            if (!boneS[bi].ok) continue;
            CVector local;
            if (!SolveLocal(boneS[bi], pos, local)) continue;
            const float m = Mag(local);
            if (m > kEyeMaxLocal) continue;
            const unsigned long long key = ((unsigned long long)id << 32) | (unsigned)(0x4000 + bi);
            EyeLocal el;
            el.local = local;
            auto it = eyePrev.find(key);
            if (it != eyePrev.end() && Mag(local - it->second.local) < kEyeTol) el.streak = it->second.streak < 100000 ? it->second.streak + 1 : it->second.streak;
            eyeCur[key] = el;
            if (el.streak >= cfgEyeStreak && (el.streak > bs || (el.streak == bs && m < bm))) { bb = bi; bs = el.streak; bm = m; bLocal = local; }
        }
        if (bb < 0) return false;
        if (!NowBone(pl, bb)) return false;
        // If the skeleton did not move although the player did, the refresh did not take: leave the corona to the old path.
        if (playerMoved && Mag(boneN[bb].o - boneS[bb].o) < 0.00001f) { stats.eyeStale++; return false; }
        CVector np = FromBone(boneN[bb], bLocal);
        const float d = Mag(np - pos);
        if (d > kMaxStep) return false;
        eyeSticky[id] = frame;
        if (d < 0.0005f) { stats.coronaSame++; return true; }
        unsigned a[24];
        memcpy(a, r.a, sizeof(a));
        a[6] = (unsigned)&np;
        cr::Replay(a);
        stats.coronaReplayed++;
        stats.coronaShifted++;
        stats.eyeBound++;
        if (d > stats.coronaMax) stats.coronaMax = d;
        return true;
    }

    // Render time: every registration made by scripts this frame is replayed at the position it should have had.
    // A corona built by a script from object X keeps the same offset in X's frame from one frame to the next. When
    // flying straight, other objects that move with X look the same, so a single frame of agreement is not proof. Each
    // (corona id, object) pair therefore keeps a streak of consecutive frames in which the offset stayed constant; any
    // turn resets the streak of every object that is not the real source. The longest streak wins, so a long beam can no
    // longer end up split between different objects.
    struct CorLocal { CVector local; int streak = 0; };
    struct CorAge   { int age = 0; unsigned tick = 0; };
    static inline std::unordered_map<unsigned, CorAge> corAge;                       // corona id -> frames seen
    static inline unsigned replayTick = 0;
    static inline double msBase = 0.0;

    // Fixed-size open-addressing table for the per-(corona, candidate) offsets. The heat vision beam registers thousands of
    // coronas per frame and each one is tested against every candidate; node-based maps made that thousands of allocations
    // per frame. An entry is valid only when its generation matches the table's, so "clear" is a counter bump.
    struct CorSlot  { unsigned long long key; float x, y, z; int streak; unsigned gen; };
    struct CorTable {
        std::vector<CorSlot> t;
        unsigned gen;           // no initialisers (static member of the enclosing class): zero until Init()
        size_t used;
        static size_t Hash(unsigned long long k) { k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33; return (size_t)k; }
        void Init() { if (t.empty()) { t.assign(32768, CorSlot{ 0ULL, 0.0f, 0.0f, 0.0f, 0, 0u }); gen = 1; used = 0; } }
        void Next() { gen++; used = 0; }
        const CorSlot* Find(unsigned long long key) const {
            const size_t mask = t.size() - 1;
            size_t i = Hash(key) & mask;
            for (size_t n = 0; n < t.size(); ++n, i = (i + 1) & mask) {
                const CorSlot& e = t[i];
                if (e.gen != gen) return nullptr;
                if (e.key == key) return &e;
            }
            return nullptr;
        }
        CorSlot* Put(unsigned long long key) {       // find or insert; null when the table is too full (the entry is simply not kept)
            const size_t mask = t.size() - 1;
            size_t i = Hash(key) & mask;
            for (size_t n = 0; n < t.size(); ++n, i = (i + 1) & mask) {
                CorSlot& e = t[i];
                if (e.gen == gen) { if (e.key == key) return &e; continue; }
                if (used * 10 >= t.size() * 8) return nullptr;
                e.gen = gen; e.key = key; e.streak = 0; used++;
                return &e;
            }
            return nullptr;
        }
        void SwapWith(CorTable& o) { t.swap(o.t); std::swap(gen, o.gen); std::swap(used, o.used); }
    };
    static inline CorTable corPrevT, corCurT;

    static double NowMs() {
        static double inv = 0.0;
        if (inv == 0.0) { LARGE_INTEGER f; QueryPerformanceFrequency(&f); inv = f.QuadPart ? 1000.0 / (double)f.QuadPart : 0.0; }
        LARGE_INTEGER c; QueryPerformanceCounter(&c);
        return (double)c.QuadPart * inv;
    }

    static void ReplayRecordedCoronas() {
        if (cr::recs.empty()) return;
        stats.coronaRecSum += (unsigned)cr::recs.size();
        if (!cfgCoronas || !cfgCoronaBlind || cands.empty()) return;

        CPlayerPed* plr = FindPlayerPed(-1);
        std::unordered_set<CPhysical*> live;
        bool needLive = false;
        for (const Cand& cd : cands) if (!cd.player) { needLive = true; break; }
        if (needLive)
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) { CObject* o = pool->GetAt(i); if (o) live.insert(o); }

        std::vector<Basis> now(cands.size());
        std::vector<char> valid(cands.size(), 0);
        for (size_t k = 0; k < cands.size(); ++k) {
            CPhysical* e = cands[k].player ? (CPhysical*)plr : cands[k].e;
            if (!e || (!cands[k].player && !live.count(e))) continue;
            if (!Capture(e, now[k])) continue;
            valid[k] = 1;
        }

        corPrevT.Init(); corCurT.Init();
        corCurT.Next();
        replayTick++;

        // bone-attached corona support (see EyeBoneCorona); everything here is inert when GlowEyeBoneRebase=0
        const unsigned eyeFrame = (unsigned)CTimer::m_FrameCounter;
        const bool eyeOn = cfgGlowEye && !eyeDisabled && eyeSnapTaken && plr && plr->m_pRwObject;
        CVector plrPos(0.0f, 0.0f, 0.0f);       // the player where the scripts saw it: the coronas were built there, not at the final pose
        if (plr) plrPos = plr->GetPosition();
        for (const Cand& cd : cands) if (cd.player) plrPos = cd.s.p;
        bool playerMoved = false;
        for (size_t k = 0; k < cands.size(); ++k)
            if (cands[k].player && valid[k]) playerMoved = Mag(now[k].p - cands[k].s.p) > 0.02f;
        eyeCur.clear();
        for (int i = 0; i < kEyeBoneCount; ++i) { boneNTried[i] = false; boneNOk[i] = false; }
        skinRefreshed = false;
        bool eyeSeenNear = false;
        if (eyeSticky.size() > 256) eyeSticky.clear();
        const std::vector<cr::Rec>& recs = cr::recs;      // recording is off while replaying, so the list is not touched
        for (const cr::Rec& r : recs) {
            const unsigned id = r.a[0];
            const CVector pos(r.x, r.y, r.z);
            const bool eyeNear = plr && Mag(pos - plrPos) < kEyeRange;
            if (eyeNear) eyeSeenNear = true;
            CorAge& ca = corAge[id];
            if (ca.tick != replayTick) { ca.tick = replayTick; ca.age++; }
            const int age = ca.age;

            int best = -1, bestStreak = 0, nearIdx = -1;
            float bestM = 1e9f, nearD = cfgBlindRadius;
            bool anyObjStreak = false;
            for (size_t k = 0; k < cands.size(); ++k) {
                if (!valid[k]) continue;
                const float d = Mag(pos - cands[k].s.p);
                if (cands.size() > 32 && d > cfgBlindRadius) continue;   // binding works at any distance; the radius only limits the many-candidate case
                const CVector local = ToLocal(cands[k].s, pos - cands[k].s.p);
                const unsigned long long key = ((unsigned long long)id << 32) | cands[k].key;
                CorLocal cl;
                cl.local = local;
                if (const CorSlot* ps = corPrevT.Find(key))
                    if (Mag(local - CVector(ps->x, ps->y, ps->z)) < 0.03f) cl.streak = ps->streak < 100000 ? ps->streak + 1 : ps->streak;
                if (CorSlot* cs = corCurT.Put(key)) { cs->x = local.x; cs->y = local.y; cs->z = local.z; cs->streak = cl.streak; }
                if (cl.streak > 0 && !cands[k].player) anyObjStreak = true;
                if (cl.streak > 0) {
                    const float m = Mag(local);
                    if (cl.streak > bestStreak || (cl.streak == bestStreak && m < bestM)) { best = (int)k; bestStreak = cl.streak; bestM = m; }
                }
                if (d < nearD) { nearD = d; nearIdx = (int)k; }
            }
            if (eyeOn && eyeNear) {
                // Only a corona that no attached object claims (or that was already bone-driven a moment ago) can come here.
                auto st = eyeSticky.find(id);
                const bool wasBone = st != eyeSticky.end() && eyeFrame - st->second <= 30;
                if ((!anyObjStreak || wasBone) && EyeBoneCorona(r, pos, plr, playerMoved, eyeFrame)) continue;
            }
            const bool bound = best >= 0;
            int use = bound ? best : (age <= 3 ? nearIdx : -1);   // brand-new id: follow the nearest object until a streak exists
            if (use < 0) { stats.coronaFresh++; continue; }       // not built from any object (a world corona): leave it alone

            const Basis& s0 = cands[use].s;
            const Basis& n0 = now[use];
            const CVector local = ToLocal(s0, pos - s0.p);
            const CVector off = FromLocal(n0, local);
            CVector np(n0.p.x + off.x, n0.p.y + off.y, n0.p.z + off.z);
            const float d = Mag(np - pos);
            if (d > kMaxStep) continue;
            if (d < 0.0005f) { stats.coronaSame++; continue; }   // already registered exactly there: a second call would change nothing
            unsigned a[24];
            memcpy(a, r.a, sizeof(a));
            a[6] = (unsigned)&np;
            cr::Replay(a);
            stats.coronaReplayed++;
            stats.coronaShifted++;
            if (bound) stats.coronaBound++; else stats.coronaBlind++;
            if (d > stats.coronaMax) stats.coronaMax = d;
        }
        corPrevT.SwapWith(corCurT);
        eyePrev.swap(eyeCur);
        eyeSnapTaken = false;
        if (eyeSeenNear) eyeNeed = 120;
        if ((replayTick & 255u) == 0)           // forget ids not seen for a while, so the table cannot grow without bound
            for (auto it = corAge.begin(); it != corAge.end(); ) { if (replayTick - it->second.tick > 256u) it = corAge.erase(it); else ++it; }
        if (corAge.size() > 65536) corAge.clear();
    }

    // The early placement exists only so the game's visibility scan sees the ped near the player. Once that scan is
    // done the ped goes back to exactly where the engine put it, so the grabbed-ped logic below judges the engine's
    // real pose (including the grab mod's own adjustments) and not a position this plugin made up a moment earlier.
    static void RestoreEnginePeds() {
        if (engineBasis.empty()) return;
        if (auto* pool = CPools::ms_pPedPool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CPed* p = pool->GetAt(i);
                if (!p || !p->m_matrix) continue;
                auto it = engineBasis.find(p);
                if (it != engineBasis.end()) p->m_matrix->pos = it->second.p;
            }
        engineBasis.clear();
    }

    static void OnFirstRender() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (resyncFrame == f) return;
        resyncFrame = f;
        const double tFrame0 = NowMs();
        done.clear();
        CollectGrabProps();

        renderedLast.swap(renderedNow);
        renderedNow.clear();
        for (CPed* p : heldLast) {
            auto vit = visPrev.find(p);
            const bool wasRendered = renderedLast.count(p) != 0;
            if (wasRendered) stats.heldRendered++; else stats.heldCulled++;
            if (vit != visPrev.end()) {
                if (wasRendered) { stats.dN++; stats.dCos += vit->second.cosA; stats.dDist += vit->second.dist; }
                else {
                    stats.ndN++; stats.ndCos += vit->second.cosA; stats.ndDist += vit->second.dist;
                    if (vit->second.cosA < 0.0f) stats.ndBehind++;
                    if (!vit->second.vis) stats.ndInvisible++;
                }
            }
        }

        CPlayerPed* p = FindPlayerPed(-1);
        if (p) {
            if (haveCurRender) { prevRenderPos = curRenderPos; havePrevRender = true; }
            curRenderPos = p->GetPosition();
            haveCurRender = true;
        }
        if (haveCurRender && havePrevRender) { stats.stepSum += Mag(curRenderPos - prevRenderPos); stats.nStep++; }

        keep070::Place(true);    // the player's hand object that carries something: first, so the chains start from it

        if (auto* pool = CPools::ms_pVehiclePool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (v && v->m_pAttachedTo) ResyncVehicleChain(v);
            }

        if (cfgObjChain)
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) {
                    CObject* o = pool->GetAt(i);
                    if (o && o->m_pAttachedTo) ResyncObjectChain(o);
                }

        UndoMmApplied();
        RestoreEnginePeds();
        RestoreGrabProps();
        if (cfgRigFollow) FollowPlayerRigs();

        if (cfgGrabbedPed) HandleGrabbedPeds();
        else { heldNow.clear(); tracks.clear(); fixedPeds.clear(); prevObjs.clear(); heldOffsets.clear(); directRiders.clear(); }
        AgeTracks();
        heldLast = heldNow;
        PrepareMmPose();
        FollowMotionMatching();
        PlaceGrabProps();
        PlaceDirectRiders();
        keep::Place();          // 09A0 objects: after Motion Matching has posed the skeleton
        keep070::Place(false);  // the other 070A objects

        if (cr::hooked) {
            const double tRep0 = NowMs();
            ReplayRecordedCoronas();
            { const double dr = NowMs() - tRep0; stats.replayMs += dr; if ((float)dr > stats.replayMax) stats.replayMax = (float)dr; }
            cr::recs.clear();
            cr::recording = true;      // next frame's script / update registrations are captured from here until the pre-visibility hook
        } else {
            BindCoronas();     // render time: every registration of this frame exists now
            ApplyCoronas();
        }
        { const double df = NowMs() - tFrame0; stats.frameMs += df; stats.timedN++; if ((float)df > stats.frameMax) stats.frameMax = (float)df; }
    }

    // Per-entity render hooks. The frame-level fix runs on the first render event; this re-checks each grabbed
    // ped right before it is drawn, so a second pass (thermal / heat vision) or anything that overwrote the matrix
    // in between gets the same corrected pose again.
    static void OnPedRender(CPed* p) {
        OnFirstRender();
        if (!renderedNow.insert(p).second) stats.pedMultiPass++;
        auto it = fixedPeds.find(p);
        if (it == fixedPeds.end()) return;
        Basis cur{};
        if (!Capture(p, cur) || !Differs(cur, it->second)) return;
        Restore(p, it->second);
        if (p->m_pRwObject) { p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim(); }
        stats.pedReapplied++;
    }

    static void OnDraw() {
        RecordParticleBones();      // every frame: the skeleton is now the one that was just drawn
        if (CRegisteredCorona* ca = CCoronas::aCoronas) {
            unsigned n = 0;
            for (int i = 0; i < kMaxCoronas; ++i) if (ca[i].m_dwId) n++;
            stats.coronaDrawSum += n; stats.drawN++;
        }
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        LoadCfg();
        bindLogged = 0;
        auto avg = [](double s, unsigned n) { return n ? s / n : 0.0; };
        unsigned heatObjs = 0;
        if (auto* op = CPools::ms_pObjectPool)
            for (int i = 0; i < op->m_nSize; ++i) { CObject* o = op->GetAt(i); if (o && o->m_nModelIndex == 3106) heatObjs++; }
        Log("frame %u | ped %d occ %d cor %d rootsync %d | avg step %.3f\n"
            "   VEHICLE chains %u moved %u max %.3f occupants %u\n"
            "   PED held frames %u seen %u rebuilt %u (global %u, assumed %u) reverted %u learned %u noPose %u calm %u | held object->player %.3f | ped->player pre %.3f post %.3f (max post %.3f) | ped->object pre %.3f post %.3f\n"
            "   PED drawn %u, NOT drawn %u | learned offset %.3f %.3f %.3f | learned axes vs object (want ~1 1 1) %.3f %.3f %.3f\n"
            "   CORONA active at render avg %.2f | at draw avg %.2f | candidates avg %.1f | bound %u (blind %u), shifted %u, re-registered %u | max shift %.3f | registered before PreRender avg %.2f (live ids avg %.2f) | hook recorded avg %.1f, replayed %u, dropped %u\n   SCENE model-3106 objects alive %u | candidates max %u (heat vision on = at least 4) | attached-object chains resynced %u (calls %u; skipped: loop %u, vehicle-root %u, ped-root %u; without render object %u)\n"
            "   RIG follow-player corrections %u (avg %.3f, max %.3f)\n"
            "   VIS not-drawn n %u avg cos %.2f avg dist %.2f behind-camera %u flagged-invisible %u | drawn n %u avg cos %.2f avg dist %.2f\n"
            "   RENDER ped multi-pass %u | ped reapplied %u | root resynced %u | root not from task %u | ped early-placed %u | construct-hook calls %u | held offsets %u | forced visible %u | ped-track now %u prev %u rejected %u\n",
            f, cfgGrabbedPed, cfgOccupants, cfgCoronas, cfgRootResync, avg(stats.stepSum, stats.nStep),
            stats.vehChains, stats.vehMoved, stats.vehMax, stats.occupants,
            stats.heldFrames, stats.pedSeen, stats.pedRebuilt, stats.pedGlobal, stats.pedAssumed, stats.pedReverted, stats.pedLearned,
            stats.pedNoPose, stats.pedCalmSkip,
            avg(stats.rootDist, stats.heldFrames),
            avg(stats.pedPlayerPre, stats.pedSeen), avg(stats.pedPlayerPost, stats.pedSeen), stats.pedPostMax,
            avg(stats.pedObjPre, stats.pedSeen), avg(stats.pedObjPost, stats.pedSeen),
            stats.heldRendered, stats.heldCulled,
            haveLearnedLog ? learnedLog.x : 0.0f, haveLearnedLog ? learnedLog.y : 0.0f, haveLearnedLog ? learnedLog.z : 0.0f,
            learnedAxes[0], learnedAxes[1], learnedAxes[2],
            avg(stats.coronaActive, stats.coronaScriptN), avg(stats.coronaDrawSum, stats.drawN), avg(stats.candCount, stats.coronaScriptN),
            stats.coronaBound, stats.coronaBlind, stats.coronaShifted, stats.coronaFresh, stats.coronaMax, avg(stats.coronaSnapSum, stats.hookCalls), avg(stats.coronaSnapIdSum, stats.hookCalls), avg(stats.coronaRecSum, stats.hookCalls), stats.coronaReplayed, cr::dropped, heatObjs, stats.candMax, stats.objChains, stats.chainCalls, stats.chainSkipLoop, stats.chainSkipVeh, stats.chainSkipPed, stats.chainNoRw, stats.rigN, avg(stats.rigDeltaSum, stats.rigN), stats.rigDeltaMax,
            stats.ndN, avg(stats.ndCos, stats.ndN), avg(stats.ndDist, stats.ndN), stats.ndBehind, stats.ndInvisible,
            stats.dN, avg(stats.dCos, stats.dN), avg(stats.dDist, stats.dN),
            stats.pedMultiPass, stats.pedReapplied, stats.rootResynced, stats.rootFromCache, stats.pedEarly, stats.hookCalls, (unsigned)heldOffsets.size(), stats.pedForcedVisible, stats.pedTrackNow, stats.pedTrackPrev, stats.pedTrackRej);
        Log("   TIMING ms per frame: plugin render-time work avg %.3f max %.3f | of which corona replay avg %.3f max %.3f | after-scripts work avg %.3f | replay calls %u, skipped as unchanged %u (over %u frames)\n",
            avg(stats.frameMs, stats.timedN), stats.frameMax, avg(stats.replayMs, stats.timedN), stats.replayMax, avg(stats.scriptMs, stats.scriptN), stats.coronaReplayed, stats.coronaSame, stats.timedN);
        Log("   MMFOLLOW %s | follow %d bone %d all-attached %d translation %d | frames with a grabbed branch %u | branches in raw space %u, already post %u | entities moved %u | max rotation %.2f deg, max shift %.3f | identity %u, bone missing %u, not world space %u, no delta %u\n",
            mmGet ? "export FOUND" : "export NOT found (rebuild Motion Matching with MM_GetPoseDelta)", cfgMmFollow, cfgMmBone, cfgMmAll, cfgMmTrans,
            stats.mmFrames, stats.mmRaw, stats.mmPost, stats.mmMoved, stats.mmMaxAng, stats.mmMaxShift, stats.mmIdentity, stats.mmBadBone, stats.mmNotWorld, stats.mmNoDelta);
        Log("   MMCARRY calm %d | export %s | frames Motion Matching was told to stay calm (grab / heat vision) %u\n", cfgMmCarry, mmSetCarry ? "FOUND" : "NOT found (needs MotionMatching v15.3.4)", stats.mmCarry);
        {
            double cps = 0.0;
#ifdef _MSC_VER
            const double el = NowMs() - msBase;
            if (el > 1.0) cps = (double)(__rdtsc() - cr::tsc0) / el;      // CPU cycles per millisecond
#endif
            const double recMs = cps > 0.0 ? (double)cr::recCycles / cps : 0.0;
            Log("   HOOK cost: RegisterCorona hook avg %.3f ms per frame (%llu calls, %llu recorded per frame avg) | corona-age table %u ids\n",
                avg(recMs, stats.timedN), (unsigned long long)cr::recCalls, (unsigned long long)(stats.timedN ? cr::recCalls / stats.timedN : 0), (unsigned)corAge.size());
            cr::recCycles = 0; cr::recCalls = 0;
        }
        Log("   GLOWEYE on %d | rebuilt from a bone %u | skeleton looked stale %u | skeleton snapshots %u | frames of need left %d | disabled %d\n", cfgGlowEye, stats.eyeBound, stats.eyeStale, stats.eyeSnap, eyeNeed, (int)eyeDisabled);
        if (CRegisteredCorona* ca = CCoronas::aCoronas) {          // snapshot of live coronas, to see what the scripts actually register
            CPlayerPed* pl = FindPlayerPed(-1);
            int shown = 0;
            for (int i = 0; i < kMaxCoronas && shown < 4; ++i) {
                if (!ca[i].m_dwId) continue;
                shown++;
                Log("   corona slot %d id %u dist-to-player %.2f registeredThisFrame %d attached %d\n", i, ca[i].m_dwId,
                    pl ? Mag(ca[i].m_vPosn - pl->GetPosition()) : 0.0f, (int)ca[i].m_bRegisteredThisFrame, (int)ca[i].m_bAttached);
            }
        }
        Log("   PARTICLEBONE on %d | system updates corrected %u\n", cfgParticleBone, fxBoneCount);
        fxBoneCount = 0;
        Log("   WORLDFX on %d radius %.1f | moved: lights %u, shadows %u, sparks %u, smoke %u\n", (int)fxw::enabled, fxw::radius,
            fxw::held[fxw::LIGHT], fxw::held[fxw::SHADOW], fxw::held[fxw::SPARKS], fxw::held[fxw::SMOKE]);
        memset(fxw::held, 0, sizeof(fxw::held));
        Log("   BLOODFX on %d radius %.1f | moved %u\n", (int)fxblood::enabled, fxblood::radius, fxblood::moved);
        fxblood::moved = 0;
        Log("   KEEPHELD on %d | taken over %u, released %u, carried now %u\n", (int)keep::enabled, keep::taken, keep::released, (unsigned)keep::items.size());
        keep::taken = keep::released = 0;
        Log("   KEEP070A on %d | taken over %u, released %u, carried now %u\n", (int)keep070::enabled, keep070::taken, keep070::released, (unsigned)keep070::items.size());
        keep070::taken = keep070::released = 0;
        cr::dropped = 0;
        stats = Stats();
    }

public:
    AttachSync() {
        char path[MAX_PATH] = {};
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&AttachSync::OnDraw, &self);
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
#ifdef _MSC_VER
        cr::tsc0 = __rdtsc(); msBase = NowMs();
#endif
        Log("AttachSync v37.9 loaded (070A objects stay on the bone; 09A0 objects stay on the bone; script blood follows the player; script lights / shadows / smoke / sparks follow the player; particles on player bones; GrabObj / GrabMS props have their own path; 069B + 04F4 actors placed by the engine; heat vision and beam use the grabbed-ped carry calm; original glow-eye bone rebase; grabbed ped: Motion Matching body lean / tilt / turn lag fade out while it is carried; no code patching; vehicle chains; grabbed ped via resolved root; per-render reapply; render-time corona rebase; bone-attached corona rebase; Motion Matching body-pose follow)\n");

        const bool earlyOk = cfgEarlyHook && InstallEarlyHook();
        if (earlyOk && cfgCoronas && cfgCoronaHook) InstallCoronaHook();

        if (InstallParticleHook()) InstallWorldFxHooks();      // independent of EarlyHook and of every other fix

        Events::processScriptsEvent += [] {
            if (!keep::installed) Log(keep::Install() ? "09A0 keeper installed\n" : "09A0 keeper NOT installed: opcode table not found\n");
            if (!keep070::installed) Log(keep070::Install() ? "070A keeper installed\n" : "070A keeper NOT installed: opcode table not found\n");
            OnScripts();
        };
        Events::reInitGameEvent += [] { keep::Reset(); keep070::Reset(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed* p)   { OnPedRender(p); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); tracks.clear(); heldNow.clear(); heldLast.clear(); renderedNow.clear(); renderedLast.clear();
            fixedPeds.clear(); prevObjs.clear(); curObjs.clear(); heldOffsets.clear(); visPrev.clear(); visCur.clear();
            cands.clear(); bindings.clear(); prevBasis.clear(); curBasis.clear(); prevLocal.clear(); nextLocal.clear();
            keep::Reset(); keep070::Reset(); fxw::count = 0; fxblood::count = 0; fxBone.reset(); eyePrev.clear(); eyeCur.clear(); eyeSticky.clear(); eyeSnapTaken = false; corPrevT.t.clear(); corCurT.t.clear(); corPrevT.gen = corCurT.gen = 1; corPrevT.used = corCurT.used = 0;
            mmSpaces.clear(); mmHeldSpaces.clear(); mmPrevPostOk = false; mmGet = nullptr; mmSetCarry = nullptr; mmCarrySent = -1; directRiders.clear(); propRoots.clear(); propKids.clear(); propOrder.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
