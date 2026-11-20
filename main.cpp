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
#include <vector>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cmath>

using namespace plugin;

/*
    AttachSync v16
    GTA SA 1.0 US / Plugin-SDK

    Root-cause approach:
      1) Do not overwrite grabbed-ped matrices with a learned/render-time pose.
      2) Re-run GTA's real CPhysical::PositionAttachedEntity() on attached
         physical entities, in parent -> child order.
      3) Refresh RenderWare/HAnim state immediately after the attachment update.
      4) Run the same native attachment pass after scripts and immediately
         before rendering, because script-created chains can otherwise be one
         native attachment update behind.
      5) Refresh the player's HAnim data after scripts, before render-time FX
         consumers read bone matrices.
      6) Keep the existing corona rebase only as a secondary correction.

    Verified Plugin-SDK addresses used by the SDK:
      CPhysical::PositionAttachedEntity() = 0x546FF0
      CWorld::ProcessAttachedEntities()   = 0x5647F0

    No arbitrary NOPs or guessed game addresses are used.
*/

class AttachSync {
    static constexpr int kMaxDepth = 16;
    static constexpr int kMaxObjects = 1024;
    static constexpr int kMaxCoronas = 64;
    static constexpr float kMaxStep = 500.0f;

    static inline int cfgGrabbedPed = 1;
    static inline int cfgHeatVision = 1;
    static inline int cfgParticles = 1;
    static inline int cfgCoronas = 1;
    static inline int cfgNativePassAfterScripts = 1;
    static inline int cfgNativePassBeforeRender = 1;
    static inline float cfgCoronaRadius = 6.0f;

    static inline char iniPath[MAX_PATH] = {};
    static inline FILE* logFile = nullptr;

    struct Basis {
        CVector r, u, a, p;
    };

    struct Cand {
        CPhysical* e = nullptr;
        bool player = false;
        unsigned key = 0;
        Basis s{};
    };

    struct Binding {
        int idx = 0;
        unsigned ckey = 0;
        CVector scriptPos{};
        CVector local{};
        CPhysical* e = nullptr;
        bool player = false;
    };

    struct Stats {
        unsigned nativePasses = 0;
        unsigned attachedSeen = 0;
        unsigned attachedMoved = 0;
        unsigned attachedRw = 0;
        unsigned attachedHAnim = 0;
        unsigned grabbedPedSeen = 0;
        unsigned grabbedPedNative = 0;
        unsigned coronaBound = 0;
        unsigned coronaShifted = 0;
        float maxMove = 0.0f;
    };

    static inline Stats stats{};

    static inline std::unordered_set<CPhysical*> processed;
    static inline std::vector<Cand> candidates;
    static inline std::vector<Binding> bindings;
    static inline std::unordered_map<unsigned long long, CVector> prevLocal, nextLocal;
    static inline std::unordered_map<unsigned, Basis> prevBasis, curBasis;

    static inline unsigned lastFrame = 0xFFFFFFFFu;
    static inline unsigned lastBeat = 0;
    static inline int bindLogged = 0;

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list ap;
        va_start(ap, fmt);
        vfprintf(logFile, fmt, ap);
        va_end(ap);
        fflush(logFile);
    }

    static float Mag(const CVector& v) {
        return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    }

    static float Dot(const CVector& a, const CVector& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static bool Capture(CPhysical* e, Basis& b) {
        if (!e || !e->m_matrix)
            return false;

        b.r = e->m_matrix->right;
        b.u = e->m_matrix->up;
        b.a = e->m_matrix->at;
        b.p = e->m_matrix->pos;
        return true;
    }

    static CVector ToLocal(const Basis& b, const CVector& v) {
        return CVector(Dot(v, b.r), Dot(v, b.u), Dot(v, b.a));
    }

    static CVector FromLocal(const Basis& b, const CVector& v) {
        return CVector(
            b.r.x * v.x + b.u.x * v.y + b.a.x * v.z,
            b.r.y * v.x + b.u.y * v.y + b.a.y * v.z,
            b.r.z * v.x + b.u.z * v.y + b.a.z * v.z
        );
    }

    static bool Moved(const Basis& a, const Basis& b) {
        return Mag(a.p - b.p) > 0.001f ||
               Dot(a.r, b.r) < 0.99999f ||
               Dot(a.u, b.u) < 0.99999f;
    }

    static unsigned EntityKey(CPhysical* e) {
        return (unsigned)(uintptr_t)e;
    }

    static unsigned CoronaKey(const CRegisteredCorona& c, int slot) {
        return c.m_dwId ? c.m_dwId : (0x80000000u | (unsigned)slot);
    }

    static void LoadCfg() {
        if (!iniPath[0])
            return;

        cfgGrabbedPed = GetPrivateProfileIntA(
            "AttachSync", "GrabbedPed", 1, iniPath);

        cfgHeatVision = GetPrivateProfileIntA(
            "AttachSync", "HeatVisionObjects", 1, iniPath);

        cfgParticles = GetPrivateProfileIntA(
            "AttachSync", "Particles", 1, iniPath);

        cfgCoronas = GetPrivateProfileIntA(
            "AttachSync", "Coronas", 1, iniPath);

        cfgNativePassAfterScripts = GetPrivateProfileIntA(
            "AttachSync", "NativePassAfterScripts", 1, iniPath);

        cfgNativePassBeforeRender = GetPrivateProfileIntA(
            "AttachSync", "NativePassBeforeRender", 1, iniPath);

        char buf[64]{};

        GetPrivateProfileStringA(
            "AttachSync", "CoronaRadius", "6.0",
            buf, sizeof(buf), iniPath);

        const float radius = (float)atof(buf);
        if (radius > 0.5f && radius < 50.0f)
            cfgCoronaRadius = radius;
    }

    /*
        This is the important part.

        The old v15 code manually rebuilt grabbed-ped matrices from a learned
        offset. That can fight the game's own attachment/turret/animation
        update.

        Here we ask the actual GTA attachment routine to position the entity.
        The SDK exposes this function and its GTA SA 1.0 US address is 0x546FF0.
    */
    static void PositionOne(CPhysical* e) {
        if (!e || !e->m_pAttachedTo || !e->m_matrix)
            return;

        if (processed.find(e) != processed.end())
            return;

        processed.insert(e);
        stats.attachedSeen++;

        const CVector before = e->GetPosition();

        e->PositionAttachedEntity();

        const float moved = Mag(e->GetPosition() - before);
        if (moved > 0.001f)
            stats.attachedMoved++;

        if (moved > stats.maxMove)
            stats.maxMove = moved;

        /*
            PositionAttachedEntity changes the game matrix. Keep RenderWare
            and ped HAnim consumers synchronized with that matrix immediately.
        */
        if (e->m_pRwObject) {
            e->UpdateRwMatrix();
            e->UpdateRwFrame();
            stats.attachedRw++;
        }

        if (e->m_nType == ENTITY_TYPE_PED) {
            CPed* ped = static_cast<CPed*>(e);
            if (ped->m_pRwObject) {
                ped->UpdateRpHAnim();
                stats.attachedHAnim++;
            }
        }
    }

    /*
        Parent-first recursive attachment walk.

        We intentionally do not use the old learned pose system. Every child
        is positioned from the current parent state, which matters when a
        chain is player -> object -> object -> effect anchor.
    */
    static void PositionChain(CPhysical* e, int depth = 0) {
        if (!e || depth >= kMaxDepth)
            return;

        CPhysical* parent = e->m_pAttachedTo;
        if (parent)
            PositionChain(parent, depth + 1);

        PositionOne(e);
    }

    static void NativeAttachmentPass() {
        if (!cfgNativePassAfterScripts && !cfgNativePassBeforeRender)
            return;

        processed.clear();

        /*
            Let the game's own global attachment processor run first. This is
            preferable to replacing its behavior with custom math.
        */
        CWorld::ProcessAttachedEntities();
        stats.nativePasses++;

        /*
            Then explicitly walk attached entities we can see in the pools.
            This catches a script-created chain immediately and makes the
            update deterministic for the high-speed render path.
        */
        if (auto* pool = CPools::ms_pObjectPool) {
            const int n = pool->m_nSize;
            const int limit = n < kMaxObjects ? n : kMaxObjects;

            for (int i = 0; i < limit; ++i) {
                CObject* o = pool->GetAt(i);
                if (o && o->m_pAttachedTo)
                    PositionChain(static_cast<CPhysical*>(o));
            }
        }

        if (auto* pool = CPools::ms_pVehiclePool) {
            const int n = pool->m_nSize;
            const int limit = n < kMaxObjects ? n : kMaxObjects;

            for (int i = 0; i < limit; ++i) {
                CVehicle* v = pool->GetAt(i);
                if (v && v->m_pAttachedTo)
                    PositionChain(static_cast<CPhysical*>(v));
            }
        }

        if (auto* pool = CPools::ms_pPedPool) {
            const int n = pool->m_nSize;
            const int limit = n < kMaxObjects ? n : kMaxObjects;

            for (int i = 0; i < limit; ++i) {
                CPed* p = pool->GetAt(i);
                if (p && p->m_pAttachedTo) {
                    ++stats.grabbedPedSeen;
                    PositionChain(static_cast<CPhysical*>(p));
                    ++stats.grabbedPedNative;
                }
            }
        }

        /*
            The player is the usual source of bone-attached script effects.
            Updating HAnim here is deliberately before the particle/render
            consumers, rather than after a particle has already rendered.
        */
        if (cfgParticles) {
            if (CPlayerPed* player = FindPlayerPed(-1)) {
                player->UpdateRwMatrix();
                player->UpdateRwFrame();
                player->UpdateRpHAnim();
            }
        }
    }

    static void CollectCandidates() {
        candidates.clear();
        prevBasis.swap(curBasis);
        curBasis.clear();

        auto add = [](CPhysical* e, bool player) {
            Basis b{};
            if (!Capture(e, b))
                return;

            Cand c;
            c.e = e;
            c.player = player;
            c.key = player ? 0xFFFFFFFFu : EntityKey(e);
            c.s = b;

            candidates.push_back(c);
            curBasis[c.key] = b;
        };

        if (CPlayerPed* p = FindPlayerPed(-1))
            add(p, true);

        if (auto* pool = CPools::ms_pObjectPool) {
            const int n = pool->m_nSize;
            const int limit = n < kMaxObjects ? n : kMaxObjects;

            for (int i = 0; i < limit; ++i) {
                CObject* o = pool->GetAt(i);
                if (o && o->m_pAttachedTo)
                    add(o, false);
            }
        }
    }

    /*
        Corona correction is intentionally secondary.

        The old v15 implementation made the corona correction the main heat
        vision fix. That cannot repair a jittering object chain. This version
        first repairs the actual physical attachment chain, then keeps the
        corona rebase for script coronas that are still registered one matrix
        behind.
    */
    static void BindCoronas() {
        bindings.clear();
        nextLocal.clear();

        if (!cfgCoronas || !CCoronas::aCoronas) {
            prevLocal.clear();
            return;
        }

        for (int i = 0; i < kMaxCoronas; ++i) {
            CRegisteredCorona& c = CCoronas::aCoronas[i];

            if (!c.m_dwId && !c.m_bRegisteredThisFrame)
                continue;

            if (c.m_bAttached)
                continue;

            const unsigned ckey = CoronaKey(c, i);

            const Cand* best = nullptr;
            CVector bestLocal{};
            float bestDist = 1.0e30f;

            for (const Cand& cd : candidates) {
                if (Mag(c.m_vPosn - cd.s.p) > cfgCoronaRadius)
                    continue;

                const CVector local =
                    ToLocal(cd.s, c.m_vPosn - cd.s.p);

                const unsigned long long key =
                    ((unsigned long long)ckey << 32) |
                    (unsigned long long)cd.key;

                nextLocal[key] = local;

                auto old = prevLocal.find(key);
                if (old == prevLocal.end())
                    continue;

                if (Mag(local - old->second) > 0.05f)
                    continue;

                auto oldBasis = prevBasis.find(cd.key);
                if (oldBasis == prevBasis.end())
                    continue;

                if (!Moved(cd.s, oldBasis->second))
                    continue;

                const float d = Mag(local);
                if (d < bestDist) {
                    bestDist = d;
                    best = &cd;
                    bestLocal = local;
                }
            }

            if (!best)
                continue;

            Binding b;
            b.idx = i;
            b.ckey = ckey;
            b.scriptPos = c.m_vPosn;
            b.local = bestLocal;
            b.e = best->e;
            b.player = best->player;

            bindings.push_back(b);
            ++stats.coronaBound;

            if (bindLogged < 4) {
                ++bindLogged;
                Log(
                    "corona slot=%d id=%u bound=%s local=%.3f %.3f %.3f\n",
                    i, c.m_dwId,
                    best->player ? "PLAYER" : "OBJECT",
                    bestLocal.x, bestLocal.y, bestLocal.z);
            }
        }

        prevLocal.swap(nextLocal);
    }

    static void ApplyCoronas() {
        if (!cfgCoronas || bindings.empty() || !CCoronas::aCoronas)
            return;

        CPlayerPed* player = FindPlayerPed(-1);

        for (const Binding& b : bindings) {
            CRegisteredCorona& c = CCoronas::aCoronas[b.idx];

            if (CoronaKey(c, b.idx) != b.ckey)
                continue;

            /*
                If another system re-registered the corona after our script
                snapshot, do not overwrite the fresh position.
            */
            if (Mag(c.m_vPosn - b.scriptPos) > 0.001f)
                continue;

            CPhysical* e = b.player
                ? static_cast<CPhysical*>(player)
                : b.e;

            if (!e)
                continue;

            Basis r{};
            if (!Capture(e, r))
                continue;

            const CVector np =
                r.p + FromLocal(r, b.local);

            const float d = Mag(np - c.m_vPosn);
            if (d > kMaxStep)
                continue;

            c.m_vPosn = np;
            ++stats.coronaShifted;
        }

        bindings.clear();
    }

    static void OnScripts() {
        LoadCfg();

        /*
            Script opcodes such as 069A/069B/0939/070A can create or change
            attachment state here. Repair that state immediately, then build
            the corona snapshot from the repaired matrices.
        */
        if (cfgNativePassAfterScripts)
            NativeAttachmentPass();

        CollectCandidates();
        BindCoronas();
    }

    static void OnFirstRender() {
        const unsigned frame =
            (unsigned)CTimer::m_FrameCounter;

        if (lastFrame == frame)
            return;

        lastFrame = frame;

        /*
            This is the late safety pass. It is deliberately native:
            no interpolation, no smoothing, no learned offsets.
        */
        if (cfgNativePassBeforeRender)
            NativeAttachmentPass();

        /*
            A grabbed ped should be left to GTA's native attachment result.
            The old v15 code's learned matrix overwrite/rollback is gone.
        */
        if (cfgGrabbedPed) {
            if (CPlayerPed* player = FindPlayerPed(-1)) {
                CTaskSimpleHoldEntity* hold =
                    player->m_pIntelligence
                    ? player->m_pIntelligence->GetTaskHold(false)
                    : nullptr;

                if (!hold && player->m_pIntelligence)
                    hold = player->m_pIntelligence->GetTaskHold(true);

                if (hold && hold->m_pEntityToHold) {
                    CEntity* e = hold->m_pEntityToHold;

                    if (e->m_nType == ENTITY_TYPE_OBJECT) {
                        CPhysical* root =
                            static_cast<CPhysical*>(e);

                        if (root->m_pAttachedTo)
                            PositionChain(root);
                    }
                }
            }
        }

        ApplyCoronas();
    }

    static void OnDraw() {
        const unsigned frame =
            (unsigned)CTimer::m_FrameCounter;

        if (frame - lastBeat < 300)
            return;

        lastBeat = frame;

        Log(
            "AttachSync v16 | frame=%u native=%u seen=%u moved=%u "
            "rw=%u hanim=%u grabbedPed=%u/%u corona=%u shifted=%u maxMove=%.4f\n",
            frame,
            stats.nativePasses,
            stats.attachedSeen,
            stats.attachedMoved,
            stats.attachedRw,
            stats.attachedHAnim,
            stats.grabbedPedNative,
            stats.grabbedPedSeen,
            stats.coronaBound,
            stats.coronaShifted,
            stats.maxMove);

        stats = Stats();
        bindLogged = 0;
    }

public:
    AttachSync() {
        char path[MAX_PATH]{};

        HMODULE self = nullptr;
        GetModuleHandleExA(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
            GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            (LPCSTR)&AttachSync::OnDraw,
            &self);

        if (GetModuleFileNameA(self, path, MAX_PATH)) {
            char* slash = strrchr(path, '\\');

            if (slash) {
                slash[1] = 0;

                strcpy_s(iniPath, path);
                strcat_s(iniPath, "AttachSync.ini");

                strcat_s(path, "AttachSync.log");
            } else {
                strcpy_s(path, "AttachSync.log");
            }
        } else {
            strcpy_s(path, "AttachSync.log");
        }

        logFile = fopen(path, "w");
        LoadCfg();

        Log(
            "AttachSync v16 loaded: native attachment resync + early HAnim + secondary corona rebasing\n");

        Events::processScriptsEvent += [] {
            OnScripts();
        };

        Events::objectRenderEvent += [](CObject*) {
            OnFirstRender();
        };

        Events::vehicleRenderEvent += [](CVehicle*) {
            OnFirstRender();
        };

        Events::pedRenderEvent += [](CPed*) {
            OnFirstRender();
        };

        Events::drawingEvent += [] {
            OnDraw();
        };

        Events::shutdownRwEvent += [] {
            processed.clear();
            candidates.clear();
            bindings.clear();
            prevLocal.clear();
            nextLocal.clear();
            prevBasis.clear();
            curBasis.clear();

            Log("AttachSync v16 shutdown\n");

            if (logFile) {
                fclose(logFile);
                logFile = nullptr;
            }
        };
    }
};

AttachSync attachSync;
