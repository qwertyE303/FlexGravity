#include "mod/FlexGravityMod.h"

#include "viz/SceneDraw.h"
#include "vt/StepHook.h"

#if defined(FLEXGRAVITY_LEGACY_BML)
#include "bml-old/BmlLegacyOverlay.h"
#endif

// Every teardown callback funnels through here.  While the engine is tearing
// the level down, no behavior may be executed and no force may be unset: doing
// so collides with the engine destroying the rigid bodies and hangs the main
// thread.  `destroyChannels == false` therefore only forgets our own state.
void FlexGravityMod::TearDownLevel(bool destroyChannels, bool clearScan) {
    m_TearingDown = true;

    if (destroyChannels) {
        DestroyForceChannels();
    } else {
        DropAllFieldForces();
    }

    // A *reset* does not recreate the level's rigid bodies: the engine keeps them and
    // only re-physicalizes the handful it rebuilds (the props that respawn, the ball).
    // Clearing the table here therefore loses every body that survives the reset --
    // measured: 111 known bodies on the first load, 23 after a reset, the player ball
    // among the missing ones.  Those bodies then get no field force at all and simply
    // fall with the engine's own gravity.  Keep them across a reset; a real level
    // change still clears everything.
    if (clearScan) {
        m_Bodies.clear();
        m_BallRadii.clear();
    }
#if defined(FLEXGRAVITY_LEGACY_BML)
    // No field-line/equipotential state exists on the original loader, but the
    // cached wake-up behavior belongs to Level_Init and must be forgotten
    // before the engine destroys that script.
    ExecuteBB::ForgetCachedWakeUp();
#else
    // Traced field lines only make sense for the level they were traced in, and
    // the equipotential lattice was sampled from that level's fields.
    DropFieldLines();
    DropEquipotentials();
#endif
    m_PendingPhysicalizeCount = 0;
    m_PendingFixedCount = 0;
    m_PendingChannelsCreated = 0;
    m_PendingChannelsRebuilt = 0;
    m_LastFieldUpdate = -1.0f;

    // A level reset is followed by OnStartLevel, which rescans; keeping the
    // previous scan around would only keep stale object ids alive.
    if (clearScan) {
        m_Scan = ScanInfo{};
    }
}

namespace {
// The physics-step callback is a plain function pointer, so it needs a way back to
// the mod instance.  There is exactly one instance per process.
FlexGravityMod *g_StepOwner = nullptr;
} // namespace

void FlexGravityMod::StepCallback() {
    if (g_StepOwner) {
        g_StepOwner->OnPhysicsStepGuarded();
    }
}

namespace {
// The plugin's Physicalize building block, chained exactly like BML chains it.
CKBEHAVIORFCT g_PhysicalizeOriginal = nullptr;
CKBehaviorPrototype *g_PhysicalizePrototype = nullptr;
int g_PhysicalizeRehangs = 0;
bool g_PhysicalizeMissingReported = false;
} // namespace

int FlexGravityMod::PhysicalizeHook(const CKBehaviorContext &context) {
    CK3dEntity *target = nullptr;
    if (CKBehavior *behavior = context.Behavior) {
        target = static_cast<CK3dEntity *>(behavior->GetTarget());
    }

    const int result = g_PhysicalizeOriginal ? g_PhysicalizeOriginal(context) : 0;

    // The rigid body exists now: BML broadcasts OnPhysicalize before it calls the
    // plugin, so m_Bodies already knows this object.  Install the field force here,
    // because the engine advances a newborn body by a couple of simulation steps right
    // after creation -- with the force missing, those steps are pure free fall, and at
    // low frame rates they threw bodies out of a thin zero-gravity region.
    if (target && g_StepOwner) {
        g_StepOwner->ApplyFieldForceToNewBody(target);
    }
    return result;
}

void FlexGravityMod::ApplyFieldForceToNewBody(CK3dEntity *target) {
    if (m_TearingDown || !m_Scan.ran || !target || !HasFields()) {
        return;
    }

    auto it = m_Bodies.find(target->GetID());
    if (it == m_Bodies.end()) {
        return;
    }
    const BodyInfo &body = it->second;
    if (body.fixed || !body.physicalized || body.mass <= 0.0f) {
        return;
    }

    // A channel whose rigid body was replaced is rebuilt by the next physics step, where
    // deleting the old behavior is safe.  Never touch it from inside a running script.
    auto channel = m_ForceChannels.find(body.objectId);
    if (channel != m_ForceChannels.end() && channel->second.needsRebuild) {
        return;
    }

    RefreshFieldTransforms();

    CK_ID freeModeBallId = 0;
    if (m_FreeMode) {
        if (CK3dEntity *ball = FindActiveBall()) {
            freeModeBallId = ball->GetID();
        }
    }

    VxVector acceleration(0.0f, 0.0f, 0.0f);
    if (!EvaluateBodyAcceleration(target, body, freeModeBallId, nullptr, &acceleration)) {
        return;
    }
    if (LengthSquared(acceleration) <= kNoAccelerationSquared) {
        return;
    }
    ApplyChannelForce(target, body, acceleration);
}

void FlexGravityMod::EnsurePhysicalizeChain() {
    if (!g_PhysicalizePrototype) {
        g_PhysicalizePrototype = CKGetPrototypeFromGuid(CKGUID(0x7522370e, 0x37ec15ec));
        if (!g_PhysicalizePrototype) {
            // Called once per frame: report the missing plugin once, not once a frame.
            if (!g_PhysicalizeMissingReported) {
                g_PhysicalizeMissingReported = true;
                LogWarn("physz-step: Physicalize prototype not found");
            }
            return;
        }
    }

    // Something else owns the function pointer again (observed: the chain survives the
    // level load batch and is gone once the level runs).  Adopt whatever is installed
    // now as the function to chain to, then put ours back on top.
    CKBEHAVIORFCT current = g_PhysicalizePrototype->GetFunction();
    if (current == &FlexGravityMod::PhysicalizeHook || !current) {
        return;
    }
    g_PhysicalizeOriginal = current;
    g_PhysicalizePrototype->SetFunction(&FlexGravityMod::PhysicalizeHook);
    if (g_PhysicalizeRehangs < 5) {
        LogWarn("physz-step: chained (replaced %p)", reinterpret_cast<void *>(current));
    }
    ++g_PhysicalizeRehangs;
}

void FlexGravityMod::SetupStepHook() {
    if (!m_BML) {
        return;
    }
    g_StepOwner = this;
    if (!stephook::Installed() && !stephook::Install(m_BML->GetCKContext())) {
        return;
    }
    stephook::SetStepCallback(&FlexGravityMod::StepCallback);
}

void FlexGravityMod::OnPhysicsStep() {
    if (m_TearingDown) {
        return;
    }
    if (m_PendingChannelRebuild) {
        m_PendingChannelRebuild = false;
        RebuildForceChannels();
    }
    if (ShouldUpdateFields()) {
        UpdateFields();
    }
    ++m_StepIndex;
}

void FlexGravityMod::OnPhysicsStepGuarded() {
    __try {
        OnPhysicsStep();
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        // A fault here must not take the process down: dropping the force for one
        // frame is recoverable, crashing mid-physics is not.
        ++m_StepCallbackFaults;
    }
}

void FlexGravityMod::OnUnload() {
    if (g_PhysicalizePrototype && g_PhysicalizeOriginal) {
        g_PhysicalizePrototype->SetFunction(g_PhysicalizeOriginal);
        g_PhysicalizePrototype = nullptr;
        g_PhysicalizeOriginal = nullptr;
    }
    stephook::SetStepCallback(nullptr);
    g_StepOwner = nullptr;
    stephook::Uninstall();
    TearDownLevel(true, true);
#if defined(FLEXGRAVITY_LEGACY_BML)
    // Destroys the mod-owned ImGui context and unregisters the render callback.
    BmlLegacyOverlayShutdown();
#endif
}

void FlexGravityMod::OnStartLevel() {
    m_TearingDown = false;

    // The physics plugin may register its manager after the mods were loaded, so a
    // failed install at load time is retried here (it is a pointer compare when it
    // succeeds, and once per level otherwise).
    SetupStepHook();
    EnsurePhysicalizeChain();
    EnsureForceBehaviorPool();
    // What the previous level measured.  One line per level start, always logged.
    LogWarn("physics step: %s faults=%d | %s", stephook::Summary(), m_StepCallbackFaults,
              stephook::Status());
    m_StepIndex = 0;
    stephook::Reset();

    // Overlay diagnostics are per level: a warning written in the menu must not
    // suppress the one that would explain a missing arrow in the level.
    m_OverlayGateWarned = false;
    m_OverlayDrawWarned = false;
    m_OverlayGateFrames = 0;
    m_OverlayProcessFrames = 0;
    m_OverlayHadFrame = false;

    CKBehavior *levelInit = m_BML ? m_BML->GetScriptByName("Level_Init") : nullptr;
    if (!m_ForceChannels.empty()) {
        if (levelInit && levelInit == m_OwnerScript) {
            // Same Level_Init object: this was a level reset.  The force behaviors
            // survived with a handle to the previous rigid body, so they have to be
            // deleted and recreated -- now, not on the next frame: a deferred rebuild
            // means one whole frame of vanilla gravity only, and at 10 fps that is
            // ~100 ms of free fall (props inside a zero-gravity region drop out of it
            // and never come back).  ApplyFieldsNow() below consumes this flag.
            m_PendingChannelRebuild = true;
        } else {
            // The level was reloaded (not just reset): the old script is gone
            // and every behavior we created with it is dangling.
            if (DebugLogging()) {
                LogInfo("Level init changed; dropping %zu stale force channel(s)",
                        m_ForceChannels.size());
            }
            m_ForceChannels.clear();
        }
    }
    m_OwnerScript = levelInit;

    m_ForceBackendFailed = false;
    m_LastAffectedCount = -1;

    Scan();
    BuildSourceIndex();

    CK3dEntity *ball = FindActiveBall();
    if (ball) {
        if (DebugLogging()) {
            bool found = false;
            const float mass = GetBodyMass(ball, &found);
            LogInfo("Active ball at level start: %s id=%s mass=%.4f known=%s",
                    SafeName(ball).c_str(), IdText(ball).c_str(), mass, BoolText(found).c_str());
        }
    } else {
        LogWarn("No active ball found at level start");
    }

    // No force work here.  Measured 2026-11-28, 10 fps, zero-gravity map, with an
    // unconditional apply at the end of this function:
    //     first load : "111 body(ies) known, 0 affected"
    //     restart    : "0 body(ies) known, 0 affected"
    // At this moment the level is not laid out yet (the ball is still at (0,0,0) in the
    // same frame, per FreeFirstPersonCamera's log) and after a restart the bodies do
    // not even exist.  A position-dependent field therefore has nothing to act on,
    // while the engine's own gravity does not care: it is one constant vector applied
    // per step.  The only moment where layout and bodies are both ready is inside the
    // physics step, which is where the force has to be installed.
}

void FlexGravityMod::OnPreLoadLevel() {
    if (DebugLogging()) {
        LogInfo("OnPreLoadLevel: tearing down (%zu channel(s))", m_ForceChannels.size());
    }
    TearDownLevel(true, true);
}

void FlexGravityMod::OnPreExitLevel() {
    if (DebugLogging()) {
        LogInfo("OnPreExitLevel: tearing down (%zu channel(s))", m_ForceChannels.size());
    }
    TearDownLevel(true, true);
}

// Engine 3D geometry has to be submitted inside the frame.  OnRender is the
// post-render callback, which is the only moment where the depth buffer is valid
// and the 3D projection is still installed; submitting the very same primitives
// from OnProcess drew nothing at all (while still paying for the vertex copy).
void FlexGravityMod::DrawSceneGeometry3D() {
#if defined(FLEXGRAVITY_LEGACY_BML)
    // The original loader build ships neither the field-line tracer nor the
    // equipotential mesher (see bml-old/CMakeLists.txt), so there is nothing to
    // submit here.  Keeping the no-op definition lets the shared call sites stay
    // unconditional.
    return;
#else
    if (m_SceneDrawGaveUp || m_TearingDown || !m_BML) {
        return;
    }
    const float nowMs =
            std::chrono::duration<float, std::milli>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!m_UseSceneDraw) {
        if (nowMs < m_SceneDrawRetryAtMs) {
            return;
        }
        m_UseSceneDraw = true;
    }
    CKRenderContext *renderContext = m_BML->GetRenderContext();
    CK3dEntity *ball = FindActiveBall();
    if (!renderContext || !ball) {
        return;
    }
    bool ok = true;
    if (m_EnableFieldLines && m_DebugMode && !m_FieldLines.empty()) {
        ok = DrawFieldLines3D(renderContext, ball) && ok;
    }
    if (m_EnableEquipotentials && !m_Equipotentials.triangles.empty()) {
        ok = DrawEquipotentials3D(renderContext, ball) && ok;
    }
    if (!ok) {
        ++m_SceneDrawFailures;
        const char *error = m_SceneDraw ? m_SceneDraw->Error() : "";
        const bool reported = error && *error;
        m_UseSceneDraw = false;
        m_SceneDrawRetryAtMs = nowMs + 2000.0f;
        CKRenderManager *manager =
                m_BML->GetCKContext() ? m_BML->GetCKContext()->GetRenderManager() : nullptr;
        // A stale device buffer is the most likely cause: drop both and let the retry
        // rebuild them from the copies we keep in system memory.
        m_SceneLineMesh.Release(manager);
        m_SceneSurfaceMesh.Release(manager);
        m_SceneLineMeshVersion = -1;
        m_SceneSurfaceMeshVersion = -1;
        if (m_SceneDrawFailures >= 5) {
            m_SceneDrawGaveUp = true;
            LogWarn("scene draw: giving up on the engine 3D path after %d failures (%s)",
                      m_SceneDrawFailures, reported ? error : "no error reported");
        } else {
            LogWarn("scene draw: engine 3D path failed (%s), 2D overlay for 2 s then retry",
                      reported ? error : "no error reported");
        }
    }
#endif // FLEXGRAVITY_LEGACY_BML
}

void FlexGravityMod::OnRender(CK_RENDER_FLAGS flags) {
    (void) flags;
    // Once per drawn frame on both loaders (BML+ reaches this from
    // ModManager::OnPostRender): the honest frame period for `fg debug perf`.
    NoteRenderTick();
    DrawSceneGeometry3D();
#if defined(FLEXGRAVITY_LEGACY_BML)
    static bool warned = false;
    if (BmlLegacyOverlayFlushPending() && !warned) {
        warned = true;
        LogWarn("overlay: submitted from OnRender (the post-sprite callback did not fire)");
    }
#endif
}

void FlexGravityMod::OnProcess() {
    if (m_TearingDown) {
        return;
    }
    // Frame period for `fg debug perf`: measured here because Process runs once
    // per game frame whether or not the overlay drew anything.
    NoteFrameTick();
    stephook::NoteFrame();
    // BML puts its own Physicalize function back when it re-hooks; take it back so the
    // chain is in place before the next frame's scripts physicalize anything.
    EnsurePhysicalizeChain();
    EnsureForceBehaviorPool();
    // The field is no longer evaluated here: OnPhysicsStep does it at the start of
    // the frame's physics step, i.e. before the integration instead of after it.
    // This callback keeps the bookkeeping and the overlay.
    FlushLogCounters();
    FlushForceLog();
    // ImGui frame order in BML 0.3.13: PreProcess(NewFrame) -> PostProcess
    // (this callback) -> ImGui::Render().  Drawing here is inside the frame;
    // OnRender runs after Render and its draw commands are discarded.
    DrawOverlayFrame();
}

void FlexGravityMod::OnPhysicalize(CK3dEntity *target, CKBOOL fixed, float friction, float elasticity, float mass,
                                   const char *collGroup, CKBOOL startFrozen, CKBOOL enableColl,
                                   CKBOOL calcMassCenter, float linearDamp, float rotDamp, const char *collSurface,
                                   VxVector massCenter, int convexCnt, CKMesh **convexMesh, int ballCnt,
                                   VxVector *ballCenter, float *ballRadius, int concaveCnt,
                                   CKMesh **concaveMesh) {
    (void) friction;
    (void) elasticity;
    (void) collGroup;
    (void) startFrozen;
    (void) enableColl;
    (void) calcMassCenter;
    (void) linearDamp;
    (void) rotDamp;
    (void) collSurface;
    (void) massCenter;
    (void) convexCnt;
    (void) convexMesh;
    (void) ballCnt;
    (void) ballCenter;
    (void) ballRadius;
    (void) concaveCnt;
    (void) concaveMesh;

    if (!target) {
        return;
    }

    BodyInfo body;
    body.objectId = target->GetID();
    body.objectName = SafeName(target);
    body.mass = mass;
    body.fixed = fixed != FALSE;
    body.physicalized = true;
    m_Bodies[body.objectId] = body;

    // No force work here: BML broadcasts this callback *before* the plugin creates the
    // rigid body (PhysicsHook.cpp: broadcast at 171, g_Physicalize at 187), so there is
    // nothing to attach a force to yet.  PhysicalizeHook does it right after creation.

    // The level script passes the collision sphere radius to the Physicalize
    // building block, and BML forwards it here.  Remember it: that is the real
    // ball radius, straight out of the Virtools data.
    if (ballCnt > 0 && ballRadius && ballRadius[0] > 0.0f) {
        m_BallRadii[body.objectId] = ballRadius[0];
    }

    if (body.fixed) {
        ++m_PendingFixedCount;
    } else {
        // Counting instead of logging: a debris-heavy level physicalizes 150+
        // bodies, and one line each buried every other diagnostic.
        ++m_PendingPhysicalizeCount;
    }

    auto channel = m_ForceChannels.find(body.objectId);
    if (channel != m_ForceChannels.end()) {
        // The rigid body was replaced (respawn, ball switch, ...).  The force
        // behavior still holds the previous body, so it has to be rebuilt
        // before it is used again.
        channel->second.active = false;
        channel->second.lastAcceleration = VxVector(0.0f, 0.0f, 0.0f);
        channel->second.lastMass = 0.0f;
        if (channel->second.behavior) {
            channel->second.needsRebuild = true;
        }
    }

    // No force work here on purpose: OnPhysicalize runs inside the engine's own
    // physics init, where creating or re-executing a behavior is not safe.  The body is
    // picked up by the next physics step, which is where the birth transient above is
    // cancelled.
}

void FlexGravityMod::OnUnphysicalize(CK3dEntity *target) {
    if (!target) {
        return;
    }

    const CK_ID objectId = target->GetID();
    auto it = m_Bodies.find(objectId);
    if (it != m_Bodies.end()) {
        it->second.physicalized = false;
    }

    auto channel = m_ForceChannels.find(objectId);
    if (channel != m_ForceChannels.end()) {
        // The rigid body is already being destroyed; calling into the behavior
        // here (UnsetPhysicsForce) hangs the engine.  Just forget the state.
        channel->second.active = false;
        channel->second.lastAcceleration = VxVector(0.0f, 0.0f, 0.0f);
        channel->second.lastMass = 0.0f;
    }
}

void FlexGravityMod::OnDead() {
    if (DebugLogging()) {
        LogInfo("OnDead: dropping field forces");
    }
    ClearAllFieldForces();
}

void FlexGravityMod::OnPreResetLevel() {
    if (DebugLogging()) {
        LogInfo("OnPreResetLevel: tearing down (%zu channel(s))", m_ForceChannels.size());
    }
    TearDownLevel(false, false);
}

// Replaces the per-object lines that used to dominate the log: one summary per
// frame at most, and only when something actually happened.
void FlexGravityMod::FlushLogCounters() {
    if (m_PendingPhysicalizeCount > 0 || m_PendingFixedCount > 0) {
        LogInfo("Physicalize: %d dynamic body/bodies, %d fixed ignored", m_PendingPhysicalizeCount,
                m_PendingFixedCount);
        m_PendingPhysicalizeCount = 0;
        m_PendingFixedCount = 0;
    }
    if (m_PendingChannelsCreated > 0 || m_PendingChannelsRebuilt > 0) {
        LogInfo("Force channels: created %d, rebuilt %d", m_PendingChannelsCreated,
                m_PendingChannelsRebuilt);
        m_PendingChannelsCreated = 0;
        m_PendingChannelsRebuilt = 0;
    }
}

