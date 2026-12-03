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
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <cmath>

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
    static unsigned sample[24]; static bool haveSample = false;
    static float nearClip = 0.0f;                       // overrides the near-clip argument of script coronas (negative = leave as is)
    static int noObstacleCheck = 0;

    static void __cdecl Record(const unsigned* args) {
        if (!recording) return;
        if (recs.size() >= kMaxRecs) { dropped++; return; }
        if (args[1] != 0) return;                       // attached to an entity: the game moves it itself
        const float* p = reinterpret_cast<const float*>(args[6]);
        if (!p || IsBadReadPtr(p, 12)) return;
        // Script coronas vanish when the camera comes close because of the near-clip argument (index 16: float nearClip)
        // and, optionally, the obstacle check (index 12). Edit the caller's own argument slots before the original runs.
        memcpy(sample, args, sizeof(sample)); haveSample = true;      // the script's own values, before any override
        unsigned* wargs = const_cast<unsigned*>(args);
        if (nearClip >= 0.0f) memcpy(&wargs[16], &nearClip, sizeof(float));
        if (noObstacleCheck) wargs[12] = 0;
        Rec r;
        memcpy(r.a, args, sizeof(r.a));
        r.x = p[0]; r.y = p[1]; r.z = p[2];
        recs.push_back(r);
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
    static constexpr float kRotKeepDot    = 0.95f;     // child orientation this far (>~18 deg) from the engine's = set on purpose by a script
    static constexpr float kRotFollowDot  = 0.998f;    // closer than this to the engine's = just follows its parent

    // AttachSync.ini (next to the .asi), section [AttachSync], reloaded every ~300 frames.
    static inline int   cfgEarlyHook = 1, cfgEarlySector = 1, cfgForceVisible = 1, cfgCoronaBlind = 1, cfgCoronaHook = 1, cfgObjChain = 1, cfgObjKeepRot = 1, cfgPedTrack = 1, cfgRigFollow = 1, cfgBoneCands = 1, cfgBoneFollow = 1;
    static inline float cfgCoronaBias = 0.08f;
    static inline float cfgCoronaMinDepth = -1.0f;      // -1 = camera near plane + 0.1; 0 = off; >0 = metres
    static inline int   cfgGrabbedPed = 1, cfgOccupants = 1, cfgGlobalPose = 1, cfgPedAligned = 0, cfgCoronas = 1, cfgRootResync = 1;
    static inline float cfgCoronaRadius = 6.0f, cfgBlindRadius = 12.0f;
    static inline CVector cfgPedOff = CVector(0.0f, -0.2f, -0.15f);
    static inline char  iniPath[MAX_PATH] = {};

    struct Basis { CVector r, u, a, p; };
    struct Pose  { bool valid = false; CVector pos, r, u, a; };
    struct Track { CPhysical* parent = nullptr; CPhysical* root = nullptr; Pose cand, learned, rel; int stable = 0; int missing = 0; int rejRun = 0; bool lastB = false; };
    struct Cand  { CPhysical* e = nullptr; bool player = false; unsigned key = 0; Basis s; int bone = 0; };
    struct Binding { int idx = 0; unsigned ckey = 0; CVector scriptPos, local; CPhysical* e = nullptr; bool player = false; };

    struct Stats {
        unsigned vehChains = 0, vehMoved = 0, occupants = 0; float vehMax = 0.0f;
        unsigned heldFrames = 0, pedSeen = 0, pedRebuilt = 0, pedGlobal = 0, pedAssumed = 0, pedReverted = 0, pedLearned = 0;
        unsigned pedNoPose = 0, pedCalmSkip = 0, rootFromCache = 0;
        unsigned heldRendered = 0, heldCulled = 0;
        unsigned pedMultiPass = 0, pedReapplied = 0, rootResynced = 0, pedEarly = 0;
        unsigned coronaDrawSum = 0, drawN = 0, hookCalls = 0, pedForcedVisible = 0, coronaBlind = 0, coronaSnapSum = 0, coronaSnapIdSum = 0, candMax = 0, coronaRecSum = 0, coronaReplayed = 0, objChains = 0, chainCalls = 0, chainSkipLoop = 0, chainSkipVeh = 0, chainSkipPed = 0, chainNoRw = 0, pedTrackNow = 0, pedTrackPrev = 0, pedTrackRej = 0, rigN = 0, boneFollow = 0;
        double rigDeltaSum = 0; float rigDeltaMax = 0.0f;
        unsigned ndN = 0, ndBehind = 0, ndInvisible = 0, dN = 0;
        double ndCos = 0, ndDist = 0, dCos = 0, dDist = 0;
        double rootDist = 0, pedPlayerPre = 0, pedPlayerPost = 0, pedObjPre = 0, pedObjPost = 0;
        float pedPostMax = 0.0f;
        double stepSum = 0; unsigned nStep = 0;
        unsigned coronaActive = 0, coronaScriptN = 0, coronaBound = 0, coronaShifted = 0, coronaFresh = 0, candCount = 0;
        float coronaMax = 0.0f;
        unsigned objKeepRot = 0, objFollowRot = 0, objGrabEngine = 0, coronaDepthFixed = 0, coronaStick = 0;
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

    static void LoadCfg() {
        if (!iniPath[0]) return;
        cfgGrabbedPed = GetPrivateProfileIntA("AttachSync", "GrabbedPed", 1, iniPath);
        cfgOccupants  = GetPrivateProfileIntA("AttachSync", "VehicleOccupants", 1, iniPath);
        cfgGlobalPose = GetPrivateProfileIntA("AttachSync", "GlobalPoseFallback", 1, iniPath);
        cfgPedAligned = GetPrivateProfileIntA("AttachSync", "PedAssumeAligned", 0, iniPath);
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
        cfgBoneCands   = GetPrivateProfileIntA("AttachSync", "BoneCandidates", 1, iniPath);
        cfgBoneFollow  = GetPrivateProfileIntA("AttachSync", "BoneFollowRoots", 1, iniPath);
        cr::noObstacleCheck = GetPrivateProfileIntA("AttachSync", "CoronaNoObstacleCheck", 0, iniPath);
        char buf[96] = {};
        GetPrivateProfileStringA("AttachSync", "CoronaRadius", "6.0", buf, sizeof(buf), iniPath);
        float r = (float)atof(buf);
        if (r > 0.5f && r < 50.0f) cfgCoronaRadius = r;
        GetPrivateProfileStringA("AttachSync", "CoronaBlindRadius", "12.0", buf, sizeof(buf), iniPath);
        r = (float)atof(buf);
        if (r > 0.2f && r < 50.0f) cfgBlindRadius = r;
        GetPrivateProfileStringA("AttachSync", "CoronaNearClip", "0.0", buf, sizeof(buf), iniPath);
        cr::nearClip = (float)atof(buf);
        GetPrivateProfileStringA("AttachSync", "CoronaCameraBias", "0.08", buf, sizeof(buf), iniPath);
        cfgCoronaBias = (float)atof(buf);          // 0.0: never fade a script corona by distance to the camera; negative: keep the script's value
        GetPrivateProfileStringA("AttachSync", "CoronaMinDepth", "-1", buf, sizeof(buf), iniPath);
        cfgCoronaMinDepth = (float)atof(buf);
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
    // Objects between the player and a grabbed ped (the 069B-attached helper, e.g. FLYG) must sit exactly where the engine's
    // attachment rule puts them for the player's FINAL matrix: offset and rotation as the script specified. Keeping an old
    // orientation for them rotates their offset with last frame's player orientation, which moves them off the scripted spot.
    static inline std::unordered_set<CPhysical*> grabChain;
    static inline std::unordered_map<CPhysical*, int> orientVote;   // >0: a script orients this object on purpose; <=0: it just follows its parent

    static void CollectGrabChains() {
        grabChain.clear();
        auto* pool = CPools::ms_pPedPool;
        CPlayerPed* pl = FindPlayerPed(-1);
        if (!pool || !pl) return;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || (CPhysical*)p == (CPhysical*)pl || !p->m_pAttachedTo) continue;
            CPhysical* chain[kMaxDepth];
            int n = 0;
            CPhysical* top = nullptr;
            for (CPhysical* e = p->m_pAttachedTo; e && n < kMaxDepth; e = e->m_pAttachedTo) { chain[n++] = e; top = e; }
            if (top != (CPhysical*)pl) continue;
            for (int k = 0; k < n; ++k) if (chain[k]->m_nType == ENTITY_TYPE_OBJECT) grabChain.insert(chain[k]);
        }
    }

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
            if (!done.insert(c).second) continue;
            Basis oldB{}, parB{};
            const bool haveOld = Capture(c, oldB) && Capture(c->m_pAttachedTo, parB);
            c->PositionAttachedEntity();
            if (cfgObjKeepRot && haveOld) {
                // The engine's call also rewrites the orientation from the parent. That is right for anything that simply
                // follows its parent (grab helpers, rigs on a bone), and wrong for an orientation a script set on purpose
                // (the heat-vision rig aims at the camera). Tell them apart per object, with hysteresis so it never flips
                // frame to frame: a deliberate orientation is far from the engine's, a followed one is within lag distance.
                Basis engB{};
                if (Capture(c, engB)) {
                    bool keep = false;
                    if (grabChain.count(c)) stats.objGrabEngine++;
                    else {
                        const float sim = fminf(Dot(engB.r, oldB.r), fminf(Dot(engB.u, oldB.u), Dot(engB.a, oldB.a)));
                        int& v = orientVote[c];
                        if (sim < kRotKeepDot) v = (v + 3 > 12) ? 12 : v + 3;
                        else if (sim > kRotFollowDot) v = (v - 1 < -12) ? -12 : v - 1;
                        keep = v > 0;
                    }
                    if (keep) {
                        // Keep what the object had and fix only the lag: the child's offset from its parent is constant in the
                        // child's own frame, so it is measured from the engine result and re-applied around the parent.
                        const CVector kp = ToLocal(engB, parB.p - engB.p);
                        const CVector off = FromLocal(oldB, kp);
                        c->m_matrix->right = oldB.r; c->m_matrix->up = oldB.u; c->m_matrix->at = oldB.a;
                        c->m_matrix->pos = CVector(parB.p.x - off.x, parB.p.y - off.y, parB.p.z - off.z);
                        stats.objKeepRot++;
                    } else if (!grabChain.count(c)) stats.objFollowRot++;
                }
            }
            // Helper objects such as model 3106 may have no render object at all: the matrix is all that matters for them.
            if (c->m_pRwObject) { c->UpdateRwMatrix(); c->UpdateRwFrame(); }
            else stats.chainNoRw++;
            stats.objChains++;
        }
    }

    // A helper object that a script puts on a bone every frame (an unattached root with attached children) is placed
    // from last frame's skeleton, so everything built on it trails the drawn body. Its pose relative to that bone,
    // as the script left it, is constant: find the bone, then place the root on the bone's pose of THIS frame.
    struct RootRel { CVector p, r, u, a; int streak = 0; };
    static inline std::unordered_map<unsigned long long, RootRel> rootPrev, rootCur;
    static inline std::unordered_set<CPhysical*> boneRoots;

    struct RootBind { int bone = 0; RootRel rel; int missing = 0; };
    static inline std::unordered_map<CPhysical*, RootBind> rootBind;

    static void FollowBoneRoots() {
        boneRoots.clear();
        rootCur.clear();
        CPlayerPed* pl = FindPlayerPed(-1);
        auto* pool = CPools::ms_pObjectPool;
        bool anyBone = false;
        for (const Cand& cd : cands) if (cd.bone) { anyBone = true; break; }
        if (!cfgBoneFollow || !pl || !pool || !anyBone) { rootPrev.clear(); rootBind.clear(); return; }
        Basis pb{};
        if (!Capture(pl, pb)) { rootPrev.clear(); return; }
        std::unordered_set<CPhysical*> roots;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CObject* o = pool->GetAt(i);
            if (!o || !o->m_pAttachedTo) continue;
            CPhysical* top = TopOf(o);
            if (!top || top == (CPhysical*)pl || top->m_nType != ENTITY_TYPE_OBJECT || !top->m_matrix) continue;
            if (Mag(top->GetPosition() - pb.p) > 5.0f) continue;
            roots.insert(top);
        }
        for (CPhysical* top : roots) {
            Basis rb{};
            if (!Capture(top, rb)) continue;

            // Relation of this root to every bone as the script left it (against last frame's skeleton).
            int bestK = -1, bestStreak = 0;
            RootRel bestRel;
            auto rel = [&](size_t k) {
                const Basis& s0 = cands[k].s;
                RootRel c;
                c.p = ToLocal(s0, rb.p - s0.p);
                c.r = ToLocal(s0, rb.r); c.u = ToLocal(s0, rb.u); c.a = ToLocal(s0, rb.a);
                return c;
            };

            RootBind* bound = nullptr;
            auto bi = rootBind.find(top);
            if (bi != rootBind.end()) {
                // Already bound: keep following that bone as long as the root still sits roughly where the script puts it.
                // (A frame in which the script did not place it, or physics nudged it, must not drop the binding.)
                int kk = -1;
                for (size_t k = 0; k < cands.size(); ++k) if (cands[k].bone == bi->second.bone) { kk = (int)k; break; }
                if (kk >= 0) {
                    const RootRel c = rel((size_t)kk);
                    const bool close = Mag(c.p - bi->second.rel.p) < 0.25f &&
                                       Dot(c.r, bi->second.rel.r) > 0.98f && Dot(c.u, bi->second.rel.u) > 0.98f;
                    bi->second.missing = close ? 0 : bi->second.missing + 1;
                } else bi->second.missing++;
                if (bi->second.missing > 20) rootBind.erase(bi);
                else bound = &bi->second;
            }

            if (!bound) {
                for (size_t k = 0; k < cands.size(); ++k) {
                    if (!cands[k].bone) continue;
                    RootRel cur = rel(k);
                    const unsigned long long key = ((unsigned long long)(uintptr_t)top << 32) | (unsigned)cands[k].bone;
                    auto it = rootPrev.find(key);
                    if (it != rootPrev.end() && Mag(cur.p - it->second.p) < 0.03f &&
                        Dot(cur.r, it->second.r) > 0.9995f && Dot(cur.u, it->second.u) > 0.9995f)
                        cur.streak = it->second.streak < 100000 ? it->second.streak + 1 : it->second.streak;
                    rootCur[key] = cur;
                    if (cur.streak > bestStreak || (cur.streak == bestStreak && cur.streak > 0 && Mag(cur.p) < Mag(bestRel.p))) {
                        bestStreak = cur.streak; bestK = (int)k; bestRel = cur;
                    }
                }
                if (bestK < 0 || bestStreak < 3) continue;
                RootBind nb;
                nb.bone = cands[bestK].bone; nb.rel = bestRel;
                bound = &(rootBind[top] = nb);
            }

            Basis bn{};
            if (!GetBoneBasis(pl, bound->bone, bn)) continue;
            const CVector off = FromLocal(bn, bound->rel.p);
            const CVector np(bn.p.x + off.x, bn.p.y + off.y, bn.p.z + off.z);
            if (Mag(np - rb.p) > 30.0f) continue;
            top->m_matrix->right = FromLocal(bn, bound->rel.r);
            top->m_matrix->up    = FromLocal(bn, bound->rel.u);
            top->m_matrix->at    = FromLocal(bn, bound->rel.a);
            top->m_matrix->pos   = np;
            if (top->m_pRwObject) { top->UpdateRwMatrix(); top->UpdateRwFrame(); }
            boneRoots.insert(top);
            stats.boneFollow++;
        }
        rootPrev.swap(rootCur);
        if (rootBind.size() > 64) rootBind.clear();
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
            if (boneRoots.count(top)) continue;                       // already placed on a bone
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
        if (!t || !t->m_pEntityToHold) return nullptr;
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

            auto rit = roots.find(root);
            if (rit == roots.end()) {
                // An object attached straight to a ped is positioned by the engine before the ped's final pose: refresh it.
                if (cfgRootResync && root != cachedRoot && root->m_pAttachedTo &&
                    root->m_pAttachedTo == player && root->m_pRwObject && !done.count(root)) {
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
            if (!t.rel.valid) {
                // First sight of this ped on this root: the engine's own pose is the only real information. Nothing is
                // invented. A lagging pose only ever adds distance, so if last frame's object explains it with a smaller
                // offset, that is the true one.
                t.rel = m;
                if (rit->second.hasPrev) {
                    const Pose mB0 = Measure(rit->second.prev, pb);
                    if (Mag(mB0.pos) + 0.05f < Mag(m.pos)) t.rel = mB0;
                }
            }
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
                // Hysteresis: stay with the interpretation used last frame unless the other clearly fits better, so the
                // ped does not flip between "engine pose" and "rebuilt from last frame's object" around one speed.
                const bool preferA = t.lastB ? (devA + 0.02f < devB) : (devA <= devB + 0.02f);
                if ((preferA && devA < kTrackTol) || (!(devB < kTrackTol) && devA < kTrackTol)) {
                    t.rel = m;
                    t.rejRun = 0;
                    t.lastB = false;
                    stats.pedTrackNow++;
                    stats.pedPlayerPost += dPlayerPre;
                    stats.pedObjPost += dObj;
                    continue;
                }
                if (devB < kTrackTol) { t.rel = mB; trackedB = true; t.rejRun = 0; t.lastB = true; stats.pedTrackPrev++; }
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
            // Neither interpretation fits (fast flight, or the mod moved the ped): hold the last good relative pose.
            const Pose* use = (trackedB || t.rel.valid) ? &t.rel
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

    // ======================= coronas (data-only: rewrites CRegisteredCorona::m_vPosn) =======================
    static unsigned CoronaKey(const CRegisteredCorona& c, int i) {
        return c.m_dwId ? c.m_dwId : (0x80000000u | (unsigned)i);
    }

    static bool Moved(const Basis& a, const Basis& b) {
        return Mag(a.p - b.p) > 0.02f || Dot(a.u, b.u) < 0.99999f || Dot(a.r, b.r) < 0.99999f;
    }

    // Right after scripts: record the matrix of everything a script could have read a position from.
    // World-space bone frames of a ped, read from the skin hierarchy the way the game's own bone functions do.
    static bool GetBoneBasis(CPed* p, int boneId, Basis& out) {
        if (!p || !p->m_pRwObject) return false;
        typedef void*     (__cdecl *FnHier)(void*);
        typedef int       (__cdecl *FnIdx)(void*, int);
        typedef RwMatrix* (__cdecl *FnMats)(void*);
        void* hier = ((FnHier)0x734A40)((void*)p->m_pRwObject);      // first skin atomic's HAnim hierarchy
        if (!hier) return false;
        const int idx = ((FnIdx)0x7C51A0)(hier, boneId);              // RpHAnimIDGetIndex
        if (idx < 0 || idx > 63) return false;
        RwMatrix* mats = ((FnMats)0x7C5120)(hier);                    // RpHAnimHierarchyGetMatrixArray
        if (!mats) return false;
        const RwMatrix& m = mats[idx];
        out.r = CVector(m.right.x, m.right.y, m.right.z);
        out.u = CVector(m.up.x, m.up.y, m.up.z);
        out.a = CVector(m.at.x, m.at.y, m.at.z);
        out.p = CVector(m.pos.x, m.pos.y, m.pos.z);
        return true;
    }
    static constexpr int kBoneIds[] = { 1, 2, 3, 4, 5, 6, 7, 8, 21, 22, 23, 24, 25, 26, 31, 32, 33, 34, 35, 36, 41, 42, 43, 44, 51, 52, 53, 54 };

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
        // The player's bones as candidates too: scripts that place coronas or helper objects on a bone read the skeleton as
        // it was last frame, so what they build follows a bone, not the ped's origin.
        if (cfgBoneCands)
            if (CPlayerPed* p = FindPlayerPed(-1))
                for (int id : kBoneIds) {
                    Basis b{};
                    if (!GetBoneBasis(p, id, b)) continue;
                    Cand c;
                    c.e = p; c.player = false; c.bone = id;
                    c.key = 0xB0000000u | (unsigned)id;
                    c.s = b;
                    cands.push_back(c);
                    curBasis[c.key] = b;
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
                if (cd.bone) continue;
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

    // ======================= frame driver =======================
    static void OnScripts() {
        CollectCandidates();   // script-time matrices; coronas are bound to them later, once this frame's registrations exist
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
        EarlyPlaceHeld();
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

    // Render time: every registration made by scripts this frame is replayed at the position it should have had.
    // A corona built by a script from object X keeps the same offset in X's frame from one frame to the next. When
    // flying straight, other objects that move with X look the same, so a single frame of agreement is not proof. Each
    // (corona id, object) pair therefore keeps a streak of consecutive frames in which the offset stayed constant; any
    // turn resets the streak of every object that is not the real source. The longest streak wins, so a long beam can no
    // longer end up split between different objects.
    struct CorLocal { CVector local; int streak = 0; };
    static inline std::unordered_map<unsigned long long, CorLocal> corPrev, corCur;
    static inline std::unordered_map<unsigned, int> corAge;                          // corona id -> frames seen
    static inline std::unordered_map<unsigned, unsigned> corPickKey;                 // corona id -> candidate key it followed last frame

    static void ReplayRecordedCoronas() {
        if (cr::recs.empty()) return;
        stats.coronaRecSum += (unsigned)cr::recs.size();
        if (!cfgCoronas || !cfgCoronaBlind || cands.empty()) return;

        CPlayerPed* plr = FindPlayerPed(-1);
        std::unordered_set<CPhysical*> live;
        bool needLive = false;
        for (const Cand& cd : cands) if (!cd.player && !cd.bone) { needLive = true; break; }
        if (needLive)
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) { CObject* o = pool->GetAt(i); if (o) live.insert(o); }

        std::vector<Basis> now(cands.size());
        std::vector<char> valid(cands.size(), 0);
        for (size_t k = 0; k < cands.size(); ++k) {
            if (cands[k].bone) { if (plr && GetBoneBasis(plr, cands[k].bone, now[k])) valid[k] = 1; continue; }
            CPhysical* e = cands[k].player ? (CPhysical*)plr : cands[k].e;
            if (!e || (!cands[k].player && !live.count(e))) continue;
            if (!Capture(e, now[k])) continue;
            valid[k] = 1;
        }

        corCur.clear();
        std::unordered_set<unsigned> seen;
        const std::vector<cr::Rec>& recs = cr::recs;      // recording is off while replaying, so the list is not touched
        for (const cr::Rec& r : recs) {
            const unsigned id = r.a[0];
            const CVector pos(r.x, r.y, r.z);
            if (seen.insert(id).second) corAge[id]++;
            const int age = corAge[id];

            int best = -1, bestStreak = 0, nearIdx = -1, prevIdx = -1, prevEff = 0;
            unsigned prevKey = 0; bool havePrevKey = false;
            { auto pk = corPickKey.find(id); if (pk != corPickKey.end()) { prevKey = pk->second; havePrevKey = true; } }
            float bestM = 1e9f, nearD = cfgBlindRadius;
            for (size_t k = 0; k < cands.size(); ++k) {
                if (!valid[k]) continue;
                const float d = Mag(pos - cands[k].s.p);
                if (cands[k].bone && d > 1.0f) continue;                  // a bone only matters for coronas close to it
                if (cands.size() > 96 && d > cfgBlindRadius) continue;    // binding works at any distance; the radius only limits the many-candidate case
                const CVector local = ToLocal(cands[k].s, pos - cands[k].s.p);
                const unsigned long long key = ((unsigned long long)id << 32) | cands[k].key;
                CorLocal cl;
                cl.local = local;
                auto it = corPrev.find(key);
                if (it != corPrev.end() && Mag(local - it->second.local) < 0.03f) cl.streak = it->second.streak < 100000 ? it->second.streak + 1 : it->second.streak;
                corCur[key] = cl;
                // A bone only wins on a clearly longer streak: an eye/beam built on a rig object must not be re-bound to the
                // skeleton (the rig is oriented by the script, the bone is not), which would tilt it.
                const int eff = cl.streak - (cands[k].bone ? 3 : 0);
                if (havePrevKey && cands[k].key == prevKey) { prevIdx = (int)k; prevEff = eff; }
                if (eff > 0) {
                    const float m = Mag(local);
                    if (eff > bestStreak || (eff == bestStreak && m < bestM)) { best = (int)k; bestStreak = eff; bestM = m; }
                }
                if (!cands[k].bone && d < nearD) { nearD = d; nearIdx = (int)k; }
            }
            // Stay on the candidate used last frame while it is still nearly as good: switching between rigidly attached
            // candidates every frame is what made the beam shimmer.
            if (best >= 0 && prevIdx >= 0 && prevIdx != best && prevEff > 0 && prevEff + 2 >= bestStreak) { best = prevIdx; stats.coronaStick++; }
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
            if (cfgCoronaBias > 0.0f) {
                // Pull the corona a little toward the camera along the view ray: the screen position does not change, but a
                // corona that sits just inside a surface (a face) or whose line of sight to the camera grazes the body
                // stops being hidden when the camera is close.
                const CVector cp = TheCamera.m_mCameraMatrix.pos;
                const CVector toCam(cp.x - np.x, cp.y - np.y, cp.z - np.z);
                const float dist = Mag(toCam);
                if (dist > 0.05f && dist < 12.0f) {
                    float b = cfgCoronaBias;
                    if (b > dist * 0.4f) b = dist * 0.4f;
                    np.x += toCam.x / dist * b; np.y += toCam.y / dist * b; np.z += toCam.z / dist * b;
                }
            }
            // Close-range visibility. A sprite whose depth in front of the camera is below the camera's near plane is
            // culled by the engine's projection. Slide it out along its own view ray to a minimum depth: the screen
            // position does not change, and the radius is scaled with the distance so it keeps the same apparent size.
            float sizeScale = 1.0f;
            {
                const CVector cp = TheCamera.m_mCameraMatrix.pos;
                const CVector fw = TheCamera.m_mCameraMatrix.up;
                const CVector rv(np.x - cp.x, np.y - cp.y, np.z - cp.z);
                const float z = Dot(rv, fw);
                float zMin = cfgCoronaMinDepth;
                if (zMin < 0.0f) {
                    const RwCamera* rc = TheCamera.m_pRwCamera;
                    zMin = (rc && rc->nearPlane > 0.0f && rc->nearPlane < 5.0f) ? rc->nearPlane + 0.1f : 0.0f;
                }
                if (zMin > 0.0f && z > 0.001f && z < zMin) {
                    const float k = zMin / z;
                    np = CVector(cp.x + rv.x * k, cp.y + rv.y * k, cp.z + rv.z * k);
                    sizeScale = k > 8.0f ? 8.0f : k;
                    stats.coronaDepthFixed++;
                }
                // the bias above also moved it toward the camera: undo its effect on apparent size
                const float d0 = Mag(CVector(pos.x - cp.x, pos.y - cp.y, pos.z - cp.z));
                const float d1 = Mag(CVector(np.x - cp.x, np.y - cp.y, np.z - cp.z));
                if (d0 > 0.05f && d1 > 0.05f) { const float q = d1 / d0; if (q > 0.25f && q < 4.0f) sizeScale *= q; }
            }
            unsigned a[24];
            memcpy(a, r.a, sizeof(a));
            if (sizeScale != 1.0f) { float rad; memcpy(&rad, &a[7], sizeof(rad)); rad *= sizeScale; memcpy(&a[7], &rad, sizeof(rad)); }
            a[6] = (unsigned)&np;
            corPickKey[id] = cands[use].key;
            cr::Replay(a);
            stats.coronaReplayed++;
            stats.coronaShifted++;
            if (bound) stats.coronaBound++; else stats.coronaBlind++;
            if (d > stats.coronaMax) stats.coronaMax = d;
        }
        corPrev.swap(corCur);
        if (corAge.size() > 65536) { corAge.clear(); corPickKey.clear(); }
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
        done.clear();
        CollectGrabChains();
        if (orientVote.size() > 512) orientVote.clear();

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

        if (auto* pool = CPools::ms_pVehiclePool)
            for (int i = 0; i < pool->m_nSize; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (v && v->m_pAttachedTo) ResyncVehicleChain(v);
            }

        FollowBoneRoots();

        if (cfgObjChain)
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) {
                    CObject* o = pool->GetAt(i);
                    if (o && o->m_pAttachedTo) ResyncObjectChain(o);
                }

        RestoreEnginePeds();
        if (cfgRigFollow) FollowPlayerRigs();

        if (cfgGrabbedPed) HandleGrabbedPeds();
        else { heldNow.clear(); tracks.clear(); fixedPeds.clear(); prevObjs.clear(); heldOffsets.clear(); }
        AgeTracks();
        heldLast = heldNow;

        if (cr::hooked) {
            ReplayRecordedCoronas();
            cr::recs.clear();
            cr::recording = true;      // next frame's script / update registrations are captured from here until the pre-visibility hook
        } else {
            BindCoronas();     // render time: every registration of this frame exists now
            ApplyCoronas();
        }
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
        auto F = [](unsigned bits) { float f; memcpy(&f, &bits, sizeof(f)); return (double)f; };
        unsigned heatObjs = 0;
        if (auto* op = CPools::ms_pObjectPool)
            for (int i = 0; i < op->m_nSize; ++i) { CObject* o = op->GetAt(i); if (o && o->m_nModelIndex == 3106) heatObjs++; }
        Log("frame %u | ped %d occ %d cor %d rootsync %d | avg step %.3f\n"
            "   VEHICLE chains %u moved %u max %.3f occupants %u\n"
            "   PED held frames %u seen %u rebuilt %u (global %u, assumed %u) reverted %u learned %u noPose %u calm %u | held object->player %.3f | ped->player pre %.3f post %.3f (max post %.3f) | ped->object pre %.3f post %.3f\n"
            "   PED drawn %u, NOT drawn %u | learned offset %.3f %.3f %.3f | learned axes vs object (want ~1 1 1) %.3f %.3f %.3f\n"
            "   CORONA active at render avg %.2f | at draw avg %.2f | candidates avg %.1f | bound %u (blind %u), shifted %u, re-registered %u | max shift %.3f | registered before PreRender avg %.2f (live ids avg %.2f) | hook recorded avg %.1f, replayed %u, dropped %u\n   SCENE model-3106 objects alive %u | candidates max %u (heat vision on = at least 4) | attached-object chains resynced %u (calls %u; skipped: loop %u, vehicle-root %u, ped-root %u; without render object %u)\n"
            "   CORONA ARGS sample (script values): radius %.3f farClip %.1f type %u flare %u reflect %u obstacle %u angle %.2f longDist %u nearClip %.2f fadeState %u fadeSpeed %.2f below %u\n"
            "   RIG follow-player corrections %u (avg %.3f, max %.3f) | bone-root follows %u\n"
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
            stats.coronaBound, stats.coronaBlind, stats.coronaShifted, stats.coronaFresh, stats.coronaMax, avg(stats.coronaSnapSum, stats.hookCalls), avg(stats.coronaSnapIdSum, stats.hookCalls), avg(stats.coronaRecSum, stats.hookCalls), stats.coronaReplayed, cr::dropped, heatObjs, stats.candMax, stats.objChains, stats.chainCalls, stats.chainSkipLoop, stats.chainSkipVeh, stats.chainSkipPed, stats.chainNoRw, F(cr::sample[7]), F(cr::sample[8]), cr::sample[9], cr::sample[10], cr::sample[11] & 0xFFu, cr::sample[12] & 0xFFu, F(cr::sample[14]), cr::sample[15] & 0xFFu, F(cr::sample[16]), cr::sample[17] & 0xFFu, F(cr::sample[18]), cr::sample[19] & 0xFFu, stats.rigN, avg(stats.rigDeltaSum, stats.rigN), stats.rigDeltaMax, stats.boneFollow,
            stats.ndN, avg(stats.ndCos, stats.ndN), avg(stats.ndDist, stats.ndN), stats.ndBehind, stats.ndInvisible,
            stats.dN, avg(stats.dCos, stats.dN), avg(stats.dDist, stats.dN),
            stats.pedMultiPass, stats.pedReapplied, stats.rootResynced, stats.rootFromCache, stats.pedEarly, stats.hookCalls, (unsigned)heldOffsets.size(), stats.pedForcedVisible, stats.pedTrackNow, stats.pedTrackPrev, stats.pedTrackRej);
        Log("   FIX36 object orientation: kept (script-set) %u, followed parent %u, grab-chain engine-exact %u | corona: depth-floored %u, stayed on previous candidate %u | grab chain objects %u\n",
            stats.objKeepRot, stats.objFollowRot, stats.objGrabEngine, stats.coronaDepthFixed, stats.coronaStick, (unsigned)grabChain.size());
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
        Log("AttachSync v36 loaded (no code patching; vehicle chains; grabbed ped via resolved root; per-render reapply; render-time corona rebase)\n");

        const bool earlyOk = cfgEarlyHook && InstallEarlyHook();
        if (earlyOk && cfgCoronas && cfgCoronaHook) InstallCoronaHook();

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed* p)   { OnPedRender(p); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); tracks.clear(); heldNow.clear(); heldLast.clear(); renderedNow.clear(); renderedLast.clear();
            fixedPeds.clear(); prevObjs.clear(); curObjs.clear(); heldOffsets.clear(); visPrev.clear(); visCur.clear();
            grabChain.clear(); orientVote.clear(); corPickKey.clear();
            cands.clear(); bindings.clear(); prevBasis.clear(); curBasis.clear(); prevLocal.clear(); nextLocal.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
