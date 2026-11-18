#include "plugin.h"
#include "CTimer.h"
#include "CObject.h"
#include "CVehicle.h"
#include <unordered_set>
#include <cstdio>
#include <cstdarg>
#include <cstring>

using namespace plugin;

template <class T>
bool SyncRwFrame(T* e) {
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

template <class T>
const char* RwApiName() {
    if constexpr (requires(T* e) { e->UpdateRwFrame(); }) return "UpdateRwFrame";
    else if constexpr (requires(T* e) { e->m_matrix->UpdateRW(); }) return "m_matrix->UpdateRW";
    else return "NONE";
}

class AttachSync {
    static inline std::unordered_set<CPhysical*> done;
    static inline unsigned lastFrame = 0xFFFFFFFF;
    static inline unsigned lastBeat = 0;
    static inline FILE* logFile = nullptr;
    static constexpr int kMaxDepth = 8;

    struct Stats {
        unsigned objRenders = 0, objAttached = 0;
        unsigned vehRenders = 0, vehAttached = 0;
        unsigned resynced = 0, movedOver = 0;
        float maxMoved = 0.0f;
    };
    static inline Stats stats;
    static inline bool seenObj = false, seenVeh = false;

    static void Log(const char* fmt, ...) {
        if (!logFile) return;
        va_list a; va_start(a, fmt);
        vfprintf(logFile, fmt, a);
        va_end(a);
        fflush(logFile);
    }

    static bool IsPhysical(CEntity* e) {
        return e && (e->m_nType == ENTITY_TYPE_OBJECT ||
                     e->m_nType == ENTITY_TYPE_VEHICLE ||
                     e->m_nType == ENTITY_TYPE_PED);
    }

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
            float len = (c->GetPosition() - before).Magnitude();
            stats.resynced++;
            if (len > 0.001f) stats.movedOver++;
            if (len > stats.maxMoved) stats.maxMoved = len;
        }
    }

    static void Heartbeat() {
        unsigned f = (unsigned)CTimer::m_FrameCounter;
        if (f - lastBeat < 300) return;
        lastBeat = f;
        Log("frame %u | objects %u (attached %u) | vehicles %u (attached %u) | resynced %u, moved>0.001: %u, max moved %.4f\n",
            f, stats.objRenders, stats.objAttached, stats.vehRenders, stats.vehAttached,
            stats.resynced, stats.movedOver, stats.maxMoved);
        stats = Stats();
    }

    static void OnRender(CPhysical* e, bool isVehicle) {
        if (!e) return;
        if (lastFrame != (unsigned)CTimer::m_FrameCounter) {
            done.clear();
            lastFrame = (unsigned)CTimer::m_FrameCounter;
        }
        (isVehicle ? stats.vehRenders : stats.objRenders)++;
        if (e->m_pAttachedTo) {
            (isVehicle ? stats.vehAttached : stats.objAttached)++;
            bool& seen = isVehicle ? seenVeh : seenObj;
            if (!seen) {
                seen = true;
                Log("first attached %s seen: parent type %d, offset %.3f %.3f %.3f\n",
                    isVehicle ? "vehicle" : "object", (int)e->m_pAttachedTo->m_nType,
                    e->m_vecAttachOffset.x, e->m_vecAttachOffset.y, e->m_vecAttachOffset.z);
            }
            ResyncChain(e);
        }
        Heartbeat();
    }

public:
    AttachSync() {
        char path[MAX_PATH] = {};
        HMODULE self = nullptr;
        GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&AttachSync::OnRender, &self);
        if (GetModuleFileNameA(self, path, MAX_PATH)) {
            char* slash = strrchr(path, '\\');
            if (slash) { slash[1] = 0; strcat_s(path, "AttachSync.log"); }
            else strcpy_s(path, "AttachSync.log");
        } else {
            strcpy_s(path, "AttachSync.log");
        }
        logFile = fopen(path, "w");
        Log("AttachSync loaded. RW update API: %s\n", RwApiName<CPhysical>());

        Events::objectRenderEvent  += [](CObject* o)  { OnRender(o, false); };
        Events::vehicleRenderEvent += [](CVehicle* v) { OnRender(v, true); };
        Events::shutdownRwEvent    += [] {
            done.clear();
            Log("shutdown\n");
            if (logFile) { fclose(logFile); logFile = nullptr; }
        };
    }
} attachSync;
