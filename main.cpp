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
    static constexpr int   kMaxDepth       = 8;
    static constexpr int   kMaxCoronas     = 64;
    static constexpr float kHeldRootRadius = 4.0f;
    static constexpr float kMinStep        = 0.01f;
    static constexpr float kMaxStep        = 500.0f;
    static constexpr float kPedMaxDist     = 6.0f;    // a held ped farther than this from the player is "lost"
    static constexpr float kCoronaTolAbs   = 0.05f;
    static constexpr float kCoronaTolRel   = 0.15f;

    // runtime config (AttachSync.ini next to the .asi, reloaded every ~300 frames)
    static inline int  cfgHeldRoot = 1, cfgHeldPed = 2, cfgOccupants = 1, cfgCoronas = 1;
    static inline char iniPath[MAX_PATH] = {};

    struct Stats {
        unsigned triggers = 0, chainResynced = 0, chainMoved = 0; float chainMax = 0.0f;
        unsigned roots = 0, rootsShifted = 0, rootStuck = 0;
        unsigned pedsHandled = 0, pedReverted = 0, viaTask = 0, viaProx = 0;
        double rootPre = 0, rootPost = 0, pedPre = 0, pedPost = 0, stepSum = 0;
        unsigned nRoot = 0, nPedPre = 0, nPedPost = 0, nStep = 0;
        unsigned occupantsMoved = 0, noRwSkipped = 0;
        unsigned coronaRaw = 0, coronaBound = 0, coronaShifted = 0;
    };
    static inline Stats stats;

    static inline FILE* logFile = nullptr;
    static inline unsigned lastBeat = 0, resyncFrame = 0xFFFFFFFF;
    static inline bool dumpCoronas = true;
    static inline std::unordered_set<CPhysical*> done, heldRoots;
    static inline std::unordered_map<CPhysical*, CVector> lastShifted;

    static inline CVector scriptPos, prevScriptPos, curRenderPos, prevRenderPos;
    static inline bool haveScript = false, havePrevScript = false, haveCurRender = false, havePrevRender = false;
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

    static void LoadCfg() {
        if (!iniPath[0]) return;
        cfgHeldRoot  = GetPrivateProfileIntA("Fix", "HeldRoot", 1, iniPath);
        cfgHeldPed   = GetPrivateProfileIntA("Fix", "HeldPed", 2, iniPath);
        cfgOccupants = GetPrivateProfileIntA("Fix", "Occupants", 1, iniPath);
        cfgCoronas   = GetPrivateProfileIntA("Fix", "Coronas", 1, iniPath);
    }

    static bool StepValid(CVector& d) {
        if (!haveCurRender || !havePrevRender) return false;
        d = curRenderPos - prevRenderPos;
        float m = Mag(d);
        return m >= kMinStep && m <= kMaxStep;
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

    // ---------- vehicle occupants (confirmed working) ----------
    static void MoveOccupant(CPed* p, const Basis& o, const Basis& n) {
        if (!p || !p->m_matrix || !p->m_pRwObject) return;
        CVector rel = p->m_matrix->pos - o.p;
        CVector r = Rebase(p->m_matrix->right, o, n);
        CVector u = Rebase(p->m_matrix->up, o, n);
        CVector a = Rebase(p->m_matrix->at, o, n);
        CVector np = n.p + Rebase(rel, o, n);
        p->m_matrix->right = r; p->m_matrix->up = u; p->m_matrix->at = a; p->m_matrix->pos = np;
        p->UpdateRwMatrix(); p->UpdateRwFrame(); p->UpdateRpHAnim();
        stats.occupantsMoved++;
    }

    static void MoveOccupants(CVehicle* v, const Basis& o, const Basis& n) {
        MoveOccupant(v->m_pDriver, o, n);
        for (int i = 0; i < 8; ++i) MoveOccupant(v->m_apPassengers[i], o, n);
    }

    template <class T>
    static void Translate(T* e, const CVector& d) {
        if (e->m_matrix) {
            e->m_matrix->pos.x += d.x; e->m_matrix->pos.y += d.y; e->m_matrix->pos.z += d.z;
            return;
        }
        CVector np = e->GetPosition();
        np.x += d.x; np.y += d.y; np.z += d.z;
        if constexpr (requires { e->SetPosn(np); }) e->SetPosn(np);
    }

    static CPhysical* TopOf(CPhysical* e) {
        int depth = 0;
        while (e && e->m_pAttachedTo && depth++ < kMaxDepth) e = e->m_pAttachedTo;
        return e;
    }

    // ---------- held roots (070A hold task) ----------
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

    static void CollectHeldRoots() {
        heldRoots.clear();
        if (CPhysical* h = FindHeldRootViaTask()) {
            if (!h->m_pAttachedTo) { heldRoots.insert(h); stats.viaTask++; }
        }
        if (heldRoots.empty() && haveCurRender) {
            // fallback: unattached object that carries attached children and sits next to the player
            auto consider = [&](CPhysical* e) {
                if (!e || !e->m_pAttachedTo) return;
                CPhysical* top = TopOf(e);
                if (!top || top->m_pAttachedTo || top->m_nType != ENTITY_TYPE_OBJECT) return;
                float dn = Mag(top->GetPosition() - curRenderPos);
                float dp = havePrevRender ? Mag(top->GetPosition() - prevRenderPos) : dn;
                if (dn < kHeldRootRadius || dp < kHeldRootRadius) { if (heldRoots.insert(top).second) stats.viaProx++; }
            };
            if (auto* pool = CPools::ms_pObjectPool)
                for (int i = 0; i < pool->m_nSize; ++i) consider(pool->GetAt(i));
            if (auto* pool = CPools::ms_pPedPool)
                for (int i = 0; i < pool->m_nSize; ++i) consider(pool->GetAt(i));
        }
        stats.roots += (unsigned)heldRoots.size();
        for (auto it = lastShifted.begin(); it != lastShifted.end(); )
            it = heldRoots.count(it->first) ? std::next(it) : lastShifted.erase(it);
    }

    static void MeasurePeds(double& sum, unsigned& cnt) {
        auto* pool = CPools::ms_pPedPool;
        if (!pool || !haveCurRender) return;
        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* p = pool->GetAt(i);
            if (!p || !p->m_pAttachedTo) continue;
            if (!heldRoots.count(TopOf(p))) continue;
            sum += Mag(p->GetPosition() - curRenderPos);
            cnt++;
        }
    }

    // The ped stays attached (m_pAttachedTo is never touched); only its matrices are corrected.
    static void HandleHeldPed(CPhysical* c) {
        if (cfgHeldPed == 0) return;
        Basis before{};
        const bool have = Capture(c, before);
        if (cfgHeldPed == 1) {
            CVector d;
            if (!StepValid(d)) return;
            Translate(c, d);
        } else {
            c->PositionAttachedEntity();
        }
        if (have && haveCurRender && Mag(c->GetPosition() - curRenderPos) > kPedMaxDist) {
            Restore(c, before);          // would have been lost: undo this frame's correction
            stats.pedReverted++;
        }
        if (c->m_pRwObject) { c->UpdateRwMatrix(); c->UpdateRwFrame(); c->UpdateRpHAnim(); }
        stats.pedsHandled++;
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
        const bool held = heldRoots.count(chain[n - 1]) != 0;

        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo) continue;                    // roots are handled separately
            const bool isPed = (c->m_nType == ENTITY_TYPE_PED);
            if (isPed && !held) continue;                       // peds only inside held chains
            if (!c->m_pRwObject && !held) { stats.noRwSkipped++; continue; }
            if (!done.insert(c).second) continue;

            if (isPed) { HandleHeldPed(c); continue; }

            Basis oldB{};
            bool haveOld = false;
            if (cfgOccupants && c->m_nType == ENTITY_TYPE_VEHICLE) haveOld = Capture(c, oldB);

            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            if (c->m_pRwObject) { c->UpdateRwMatrix(); c->UpdateRwFrame(); }
            float len = Mag(c->GetPosition() - before);
            stats.chainResynced++;
            if (len > 0.001f) stats.chainMoved++;
            if (len > stats.chainMax) stats.chainMax = len;

            if (haveOld && len > 0.0001f) {
                Basis newB{};
                if (Capture(c, newB)) MoveOccupants(static_cast<CVehicle*>(c), oldB, newB);
            }
        }
    }

    static void ResyncAll() {
        done.clear();
        CollectHeldRoots();

        for (CPhysical* r : heldRoots) { stats.rootPre += Mag(r->GetPosition() - curRenderPos); stats.nRoot++; }
        MeasurePeds(stats.pedPre, stats.nPedPre);

        CVector d;
        const bool stepOk = StepValid(d);
        if (stepOk) { stats.stepSum += Mag(d); stats.nStep++; }
        if (cfgHeldRoot && stepOk) {
            for (CPhysical* r : heldRoots) {
                if (!done.insert(r).second) continue;
                auto it = lastShifted.find(r);
                if (it != lastShifted.end() && Mag(r->GetPosition() - it->second) < 0.0005f) {
                    // Nothing repositioned the object since our last shift: shifting again would drift it away.
                    stats.rootStuck++;
                    continue;
                }
                Translate(r, d);
                if (r->m_pRwObject) { r->UpdateRwMatrix(); r->UpdateRwFrame(); }
                lastShifted[r] = r->GetPosition();
                stats.rootsShifted++;
            }
        }

        if (auto* pool = CPools::ms_pObjectPool)
            for (int i = 0; i < pool->m_nSize; ++i) { CObject* o = pool->GetAt(i); if (o && o->m_pAttachedTo) ResyncChain(o); }
        if (auto* pool = CPools::ms_pVehiclePool)
            for (int i = 0; i < pool->m_nSize; ++i) { CVehicle* v = pool->GetAt(i); if (v && v->m_pAttachedTo) ResyncChain(v); }
        if (auto* pool = CPools::ms_pPedPool)
            for (int i = 0; i < pool->m_nSize; ++i) { CPed* p = pool->GetAt(i); if (p && p->m_pAttachedTo) ResyncChain(p); }

        for (CPhysical* r : heldRoots) stats.rootPost += Mag(r->GetPosition() - curRenderPos);
        MeasurePeds(stats.pedPost, stats.nPedPost);
    }

    // ---------- coronas ----------
    static void OnScripts() {
        CPlayerPed* p = FindPlayerPed(-1);
        if (!p) { haveScript = false; return; }
        if (haveScript) { prevScriptPos = scriptPos; havePrevScript = true; }
        scriptPos = p->GetPosition();
        haveScript = true;
    }

    static void ApplyCoronaShift() {
        CRegisteredCorona* arr = CCoronas::aCoronas;
        if (dumpCoronas) Log("corona dump: aCoronas=%p NumCoronas=%u\n", (void*)arr, (unsigned)CCoronas::NumCoronas);
        if (!arr) { dumpCoronas = false; return; }

        const bool canTest = cfgCoronas && haveScript && havePrevScript && haveCurRender;
        CVector dS(0, 0, 0), shift(0, 0, 0);
        float dSm = 0, shiftM = 0;
        if (canTest) {
            dS = scriptPos - prevScriptPos;   dSm = Mag(dS);
            shift = curRenderPos - scriptPos; shiftM = Mag(shift);
        }
        std::unordered_map<unsigned, CVector> now;
        int dumped = 0;
        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = arr[i];
            const bool active = c.m_dwId != 0 || c.m_bRegisteredThisFrame;
            if (dumpCoronas && active && dumped < 5) {
                dumped++;
                Log("  corona[%d] id %u pos %.2f %.2f %.2f regThisFrame %d attached %d\n",
                    i, c.m_dwId, c.m_vPosn.x, c.m_vPosn.y, c.m_vPosn.z, (int)c.m_bRegisteredThisFrame, (int)c.m_bAttached);
            }
            if (!c.m_dwId) continue;
            stats.coronaRaw++;
            now[c.m_dwId] = c.m_vPosn;
            if (c.m_bAttached || !canTest) continue;
            auto it = coronaPrev.find(c.m_dwId);
            if (it == coronaPrev.end()) continue;
            if (dSm < kMinStep || dSm > kMaxStep || shiftM > kMaxStep) continue;
            CVector dc = c.m_vPosn - it->second;
            if (Mag(dc - dS) > kCoronaTolAbs + kCoronaTolRel * dSm) continue;
            stats.coronaBound++;
            c.m_vPosn.x += shift.x; c.m_vPosn.y += shift.y; c.m_vPosn.z += shift.z;
            stats.coronaShifted++;
        }
        coronaPrev.swap(now);
        dumpCoronas = false;
    }

    // ---------- frame driver ----------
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
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        LoadCfg();
        auto avg = [](double s, unsigned n) { return n ? s / n : 0.0; };
        Log("frame %u | cfg root %d ped %d occ %d cor %d | held roots %u (task %u, prox %u) shifted %u stuck %u | pedsHandled %u reverted %u | avg step %.3f | root dist pre %.3f post %.3f | ped dist pre %.3f post %.3f (n=%u) | chain %u moved %u max %.3f noRW %u | occupants %u | coronas raw %u bound %u shifted %u\n",
            f, cfgHeldRoot, cfgHeldPed, cfgOccupants, cfgCoronas,
            stats.roots, stats.viaTask, stats.viaProx, stats.rootsShifted, stats.rootStuck,
            stats.pedsHandled, stats.pedReverted,
            avg(stats.stepSum, stats.nStep),
            avg(stats.rootPre, stats.nRoot), avg(stats.rootPost, stats.nRoot),
            avg(stats.pedPre, stats.nPedPre), avg(stats.pedPost, stats.nPedPost), stats.nPedPost,
            stats.chainResynced, stats.chainMoved, stats.chainMax, stats.noRwSkipped,
            stats.occupantsMoved, stats.coronaRaw, stats.coronaBound, stats.coronaShifted);
        stats = Stats();
        dumpCoronas = true;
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
        Log("AttachSync v8 loaded (hold-task roots with drift guard, ped vanish guard, ini toggles, corona dump)\n");

        Events::processScriptsEvent += [] { OnScripts(); };
        Events::objectRenderEvent   += [](CObject*)  { OnFirstRender(); };
        Events::vehicleRenderEvent  += [](CVehicle*) { OnFirstRender(); };
        Events::pedRenderEvent      += [](CPed*)     { OnFirstRender(); };
        Events::drawingEvent        += [] { OnDraw(); };
        Events::shutdownRwEvent     += [] {
            done.clear(); heldRoots.clear(); lastShifted.clear(); coronaPrev.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
