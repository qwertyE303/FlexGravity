#include "vt/StepHook.h"

#include "mod/FlexGravityMod.h"

#include <windows.h>

#include <cstdio>
#include <cstring>

namespace {

// What the static analysis of physics_RT.dll found (TERRATOOLS / IPion plugin,
// build stamp 2002-10-15):
//
//   CKGetPluginInfoCount() -> 2 entries ("TERRATOOLS", "Physics Building Blocks")
//   manager "Physics Manager", registered with CKGUID(0x6BED328B, 0x141F5148)
//   manager vtable          RVA 0x632D0
//   GetValidFunctionsMask   0x43EC  (PostProcess 0x8 included)
//   vtable slot 6           PostProcess, RVA 0x7CE0
//
// PostProcess is the per-frame physics entry: CKContext::Process runs the frame's
// scripts first and calls the managers' PostProcess afterwards, and this one
// accumulates the frame time and hands it to the IPion environment, which then
// integrates.  It is therefore the last moment at which this frame's force can be
// installed, and the first moment at which a new level is fully laid out.
constexpr unsigned kPostProcessSlot = 6;
constexpr unsigned kVtableSlots = 40;
constexpr unsigned kManagerGuidLow = 0x6BED328B;
constexpr unsigned kManagerGuidHigh = 0x141F5148;
constexpr unsigned kExpectedVtableRva = 0x632D0;
constexpr unsigned kExpectedPostProcessRva = 0x7CE0;

typedef int(__fastcall *PostProcessFn)(void *self, void *unused);

char g_Status[512] = "stephook: never attempted";
char g_Chain[320] = "slot6 not inspected";

// Module-relative offset of a pointer, so a log line can be compared directly with
// the static disassembly (RVA) instead of with absolute addresses.
unsigned SlotRva(void *module, void *pointer) {
    return static_cast<unsigned>(static_cast<char *>(pointer) - static_cast<char *>(module));
}
void *g_Manager = nullptr;
void **g_OriginalVtable = nullptr;
PostProcessFn g_Original = nullptr;
void *g_PatchedVtable[kVtableSlots] = {};
volatile LONG g_Calls = 0;
bool g_Installed = false;

// Per-frame histogram, touched only from NoteFrame (the frame callback).
unsigned long long g_LastCalls = 0;
unsigned long long g_Frames = 0;
unsigned g_MinPerFrame = 0xFFFFFFFFu;
unsigned g_MaxPerFrame = 0;
unsigned g_ZeroFrames = 0;
unsigned g_OneFrames = 0;
unsigned g_MultiFrames = 0;

void (*g_StepCallback)() = nullptr;
volatile LONG g_InCallback = 0;

int __fastcall HookedPostProcess(void *self, void *unused) {
    InterlockedIncrement(&g_Calls);
    // The callback must never run twice in one call, even if a behavior executed
    // from it ends up processing the context again.
    if (g_StepCallback && InterlockedExchange(&g_InCallback, 1) == 0) {
        g_StepCallback();
        InterlockedExchange(&g_InCallback, 0);
    }
    return g_Original(self, unused);
}

} // namespace

namespace stephook {

bool Install(CKContext *context) {
    if (g_Installed) {
        return true;
    }
    if (!context) {
        std::snprintf(g_Status, sizeof(g_Status), "no CKContext");
        return false;
    }
    HMODULE module = GetModuleHandleA("physics_RT.dll");
    if (!module) {
        std::snprintf(g_Status, sizeof(g_Status), "physics_RT.dll not loaded (ctx=%p)",
                      static_cast<void *>(context));
        return false;
    }
    CKBaseManager *manager =
            context->GetManagerByGuid(CKGUID(kManagerGuidLow, kManagerGuidHigh));
    bool swapped = false;
    if (!manager) {
        // The two dwords of CKGUID are easy to transpose; try the other order.
        manager = context->GetManagerByGuid(CKGUID(kManagerGuidHigh, kManagerGuidLow));
        swapped = manager != nullptr;
    }
    if (!manager) {
        std::snprintf(g_Status, sizeof(g_Status),
                      "no manager for GUID 6BED328B/141F5148 (ctx=%p module=%p)",
                      static_cast<void *>(context), static_cast<void *>(module));
        return false;
    }

    char *base = reinterpret_cast<char *>(module);
    void **vtable = *reinterpret_cast<void ***>(manager);
    // Fingerprint the table at three slots the disassembly knows (0, 1 and 7), so a
    // different plugin build cannot be patched by accident.  Slot 6 is deliberately
    // NOT part of the check: it is rewritten at run time by whoever runs physics
    // after us (BML+ installs its own wrapper there), so the live value is captured
    // and chained instead of compared.
    const bool imageMatches =
            vtable == reinterpret_cast<void **>(base + kExpectedVtableRva) &&
            vtable[0] == base + 0x69B0 && vtable[1] == base + 0x8DF0 &&
            vtable[kPostProcessSlot + 1] == base + 0x8DE0;
    if (!imageMatches) {
        char slots[200];
        std::snprintf(slots, sizeof(slots),
                      "+0x%X +0x%X +0x%X +0x%X +0x%X +0x%X +0x%X +0x%X",
                      SlotRva(module, vtable[0]), SlotRva(module, vtable[1]),
                      SlotRva(module, vtable[2]), SlotRva(module, vtable[3]),
                      SlotRva(module, vtable[4]), SlotRva(module, vtable[5]),
                      SlotRva(module, vtable[6]), SlotRva(module, vtable[7]));
        std::snprintf(g_Status, sizeof(g_Status),
                      "layout mismatch: module=%p manager=%p vtable=+0x%X expected=+0x%X "
                      "slots=%s",
                      static_cast<void *>(module), static_cast<void *>(manager),
                      SlotRva(module, vtable), kExpectedVtableRva, slots);
        return false;
    }

    void *current = vtable[kPostProcessSlot];
    MEMORY_BASIC_INFORMATION info = {};
    if (!current || VirtualQuery(current, &info, sizeof(info)) == 0) {
        std::snprintf(g_Status, sizeof(g_Status), "slot%u is not a mapped address (%p)",
                      kPostProcessSlot, current);
        return false;
    }
    char owner[MAX_PATH] = "unknown";
    if (info.Type == MEM_IMAGE) {
        if (!GetModuleFileNameA(reinterpret_cast<HMODULE>(info.AllocationBase), owner,
                                sizeof(owner))) {
            std::snprintf(owner, sizeof(owner), "image@%p", info.AllocationBase);
        }
    } else {
        std::snprintf(owner, sizeof(owner), "%s@%p",
                      info.Type == MEM_PRIVATE ? "private" : "mapped", info.AllocationBase);
    }
    const DWORD protect = info.Protect & 0xFFu;
    const bool executable = protect == PAGE_EXECUTE || protect == PAGE_EXECUTE_READ ||
                            protect == PAGE_EXECUTE_READWRITE ||
                            protect == PAGE_EXECUTE_WRITECOPY;
    std::snprintf(g_Chain, sizeof(g_Chain), "slot%u chained into %s (+0x%X)", kPostProcessSlot,
                  owner,
                  static_cast<unsigned>(static_cast<char *>(current) -
                                        static_cast<char *>(info.AllocationBase)));
    if (!executable) {
        std::snprintf(g_Status, sizeof(g_Status),
                      "slot%u is not executable (%p, %s, protect=0x%lX)", kPostProcessSlot,
                      current, owner, static_cast<unsigned long>(protect));
        return false;
    }

    std::memcpy(g_PatchedVtable, vtable, sizeof(void *) * kVtableSlots);
    g_Original = reinterpret_cast<PostProcessFn>(current);
    g_PatchedVtable[kPostProcessSlot] = reinterpret_cast<void *>(&HookedPostProcess);
    g_OriginalVtable = vtable;
    g_Manager = manager;
    *reinterpret_cast<void ***>(manager) = g_PatchedVtable;
    g_Installed = true;
    std::snprintf(g_Status, sizeof(g_Status), "installed: manager=%p slot6=%p%s | %s",
                  static_cast<void *>(manager), current, swapped ? " (guid swapped)" : "",
                  g_Chain);
    return true;
}

void Uninstall() {
    if (!g_Installed || !g_Manager) {
        return;
    }
    *reinterpret_cast<void ***>(g_Manager) = g_OriginalVtable;
    g_Installed = false;
}

bool Installed() {
    return g_Installed;
}

void SetStepCallback(void (*callback)()) {
    g_StepCallback = callback;
}

unsigned long long CallCount() {
    return static_cast<unsigned long long>(g_Calls);
}

void NoteFrame() {
    const unsigned long long calls = static_cast<unsigned long long>(g_Calls);
    const unsigned delta = static_cast<unsigned>(calls - g_LastCalls);
    g_LastCalls = calls;
    ++g_Frames;
    if (delta == 0) {
        ++g_ZeroFrames;
    } else if (delta == 1) {
        ++g_OneFrames;
    } else {
        ++g_MultiFrames;
    }
    if (delta < g_MinPerFrame) {
        g_MinPerFrame = delta;
    }
    if (delta > g_MaxPerFrame) {
        g_MaxPerFrame = delta;
    }
}

const char *Status() {
    return g_Status;
}

const char *Summary() {
    static char buffer[256];
    if (!g_Installed) {
        return "stephook: not installed";
    }
    if (g_Frames == 0) {
        return "stephook: no frame measured yet";
    }
    std::snprintf(buffer, sizeof(buffer),
                  "stephook: frames=%llu calls=%llu min=%u max=%u perFrame "
                  "(0:%u 1:%u >1:%u)",
                  g_Frames, static_cast<unsigned long long>(g_Calls), g_MinPerFrame,
                  g_MaxPerFrame, g_ZeroFrames, g_OneFrames, g_MultiFrames);
    return buffer;
}

void Reset() {
    g_LastCalls = static_cast<unsigned long long>(g_Calls);
    g_Frames = 0;
    g_MinPerFrame = 0xFFFFFFFFu;
    g_MaxPerFrame = 0;
    g_ZeroFrames = 0;
    g_OneFrames = 0;
    g_MultiFrames = 0;
}

} // namespace stephook
