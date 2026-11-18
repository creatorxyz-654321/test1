#include "plugin.h"
#include "CTimer.h"
#include "CObject.h"
#include "CVehicle.h"
#include "CPed.h"
#include <unordered_set>
#include <cstdio>

using namespace plugin;

// Pushes the corrected matrix to the RenderWare frame using whichever API
// this Plugin-SDK version exposes. Returns false if neither exists.
template <class T>
constexpr bool SyncRwFrame(T* e) {
    if constexpr (requires { e->UpdateRwFrame(); }) {
        e->UpdateRwFrame();
        return true;
    } else if constexpr (requires { e->m_matrix->UpdateRW(); }) {
        if (e->m_matrix) e->m_matrix->UpdateRW();
        return true;
    } else {
        return false;
    }
}

class AttachSync {
    static inline std::unordered_set<CPhysical*> done;
    static inline unsigned lastFrame = 0xFFFFFFFF;
    static inline FILE* logFile = nullptr;
    static constexpr int kMaxDepth = 8;

    static bool IsPhysical(CEntity* e) {
        return e && (e->m_nType == ENTITY_TYPE_OBJECT ||
                     e->m_nType == ENTITY_TYPE_VEHICLE ||
                     e->m_nType == ENTITY_TYPE_PED);
    }

    // Re-position one attachment chain top-down. Roots (no m_pAttachedTo) are
    // left alone, as are peds: only objects/vehicles are rewritten.
    static void ResyncChain(CPhysical* e) {
        CPhysical* chain[kMaxDepth];
        int n = 0;
        for (CPhysical* cur = e; cur && n < kMaxDepth; ) {
            chain[n++] = cur;
            CEntity* parent = cur->m_pAttachedTo;
            if (!parent || !IsPhysical(parent)) break;
            cur = static_cast<CPhysical*>(parent);
        }
        for (int i = n - 1; i >= 0; --i) {
            CPhysical* c = chain[i];
            if (!c->m_pAttachedTo || !c->m_pRwObject) continue;
            if (c->m_nType == ENTITY_TYPE_PED) continue;
            if (!done.insert(c).second) continue;   // once per frame
            CVector before = c->GetPosition();
            c->PositionAttachedEntity();
            SyncRwFrame(c);
            if (logFile) {
                CVector d = c->GetPosition() - before;
                float len = d.Magnitude();
                if (len > 0.001f)
                    fprintf(logFile, "frame %u type %d moved %.4f\n",
                            (unsigned)CTimer::m_FrameCounter, (int)c->m_nType, len);
            }
        }
    }

    static void OnRender(CPhysical* e) {
        if (!e || !e->m_pAttachedTo) return;
        if (lastFrame != (unsigned)CTimer::m_FrameCounter) {
            done.clear();
            lastFrame = (unsigned)CTimer::m_FrameCounter;
        }
        ResyncChain(e);
    }

public:
    AttachSync() {
        logFile = fopen("AttachSync.log", "w");
        if (logFile) {
            CPhysical* probe = nullptr;
            if (!SyncRwFrame(probe) && false) {}   // keeps the template instantiated
            fprintf(logFile, "AttachSync loaded. RW update API: %s\n",
                    requires(CPhysical* p) { p->UpdateRwFrame(); } ? "UpdateRwFrame"
                    : requires(CPhysical* p) { p->m_matrix->UpdateRW(); } ? "m_matrix->UpdateRW"
                    : "NONE (matrices updated but RW frame not synced)");
            fflush(logFile);
        }
        Events::objectRenderEvent  += [](CObject* o)  { OnRender(o); };
        Events::vehicleRenderEvent += [](CVehicle* v) { OnRender(v); };
        Events::shutdownRwEvent    += [] {
            done.clear();
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
