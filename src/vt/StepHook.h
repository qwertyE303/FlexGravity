#pragma once

// Observation-only hook on the physics manager's per-frame step (physics_RT.dll).
// Stage C, phase 1: it only counts calls and never writes to the engine, so the
// physics result is bit-identical to a build without it.
namespace stephook {

// Installs the vtable hook.  Safe to call more than once.  Returns false (and
// changes nothing) when the physics plugin is not loaded or its layout is not
// the one this hook was written for -- a different physics build must never be
// patched by guesswork.
bool Install(CKContext *context);

// Restores the original vtable pointer.  Idempotent.
void Uninstall();

bool Installed();

// Installs the per-step callback.  It runs at the very start of the chained
// PostProcess, i.e. before this frame's integration and after the frame's scripts.
// Pass nullptr to detach.
void SetStepCallback(void (*callback)());

// Calls counted since the process started.
unsigned long long CallCount();

// Called once per frame (BML OnProcess) to fold the delta into the histogram.
void NoteFrame();

// One-line summary of the frames counted since the last Reset().
const char *Summary();

// Why the last Install() attempt succeeded or failed (module/manager/vtable values).
const char *Status();

void Reset();

} // namespace stephook
