// ===========================================================================
// OverlayPerf.cpp - the overlay's own stopwatch (stage 0.1).
// ---------------------------------------------------------------------------
// Every overlay phase is timed with a PhaseScope on the stack.  The totals are
// collected into a sliding window of kPerfWindowFrames frames and reported by
// "fg debug perf", so "the overlay costs N ms per frame" becomes a measured
// number instead of a guess.  Nothing in this file changes what the overlay
// draws.
//
// The frame period itself is measured in OnProcess (NoteFrameTick): that is the
// rate the player actually sees, and it is the number every timing below has to
// be compared against.
// ===========================================================================
#include "mod/FlexGravityMod.h"

#include "viz/SceneDraw.h"

namespace {

float Milliseconds(std::chrono::steady_clock::duration span) {
    return std::chrono::duration<float, std::milli>(span).count();
}

} // namespace

FlexGravityMod::PhaseScope::PhaseScope(FlexGravityMod &mod, int phase)
        : m_Mod(mod), m_Phase(phase), m_Start(std::chrono::steady_clock::now()) {}

FlexGravityMod::PhaseScope::~PhaseScope() {
    if (m_Phase < 0 || m_Phase >= PerfPhaseCount) {
        return;
    }
    const float elapsed = Milliseconds(std::chrono::steady_clock::now() - m_Start);
    m_Mod.m_PerfFrameMs[m_Phase] += elapsed;
    if (elapsed > m_Mod.m_PerfPeakMs[m_Phase]) {
        m_Mod.m_PerfPeakMs[m_Phase] = elapsed;
    }
}

// Called once per Process (i.e. once per game frame).  The period is smoothed so
// that a level load or a console command (which stall one frame) does not make
// the reported rate meaningless.
void FlexGravityMod::NoteFrameTick() {
    const auto now = std::chrono::steady_clock::now();
    if (m_PerfTickValid) {
        const float gap = Milliseconds(now - m_PerfLastTick);
        m_PerfFrameGapMs = m_PerfFrameGapMs > 0.0f ? m_PerfFrameGapMs * 0.8f + gap * 0.2f : gap;
        if (m_PerfFrameGapMs > 1000.0f) {
            // A long stall (alt-tab, level load) is not a frame at all.
            m_PerfFrameGapMs = gap;
        }
    }
    m_PerfLastTick = now;
    m_PerfTickValid = true;
}

// Once per drawn frame (OnRender): the period the player actually sees.
void FlexGravityMod::NoteRenderTick() {
    const auto now = std::chrono::steady_clock::now();
    if (m_PerfRenderTickValid) {
        const float gap = Milliseconds(now - m_PerfLastRenderTick);
        m_PerfRenderGapMs = m_PerfRenderGapMs > 0.0f ? m_PerfRenderGapMs * 0.8f + gap * 0.2f : gap;
        if (m_PerfRenderGapMs > 1000.0f) {
            m_PerfRenderGapMs = gap;
        }
    }
    m_PerfLastRenderTick = now;
    m_PerfRenderTickValid = true;
    ++m_PerfWindowRenderFrames;
}

void FlexGravityMod::NoteForceLog(const std::string &name, const VxVector &acceleration) {
    const float magnitude = std::sqrt(acceleration.x * acceleration.x +
                                      acceleration.y * acceleration.y +
                                      acceleration.z * acceleration.z);
    ++m_ForceLogCount;
    m_ForceLogSum += magnitude;
    if (magnitude >= m_ForceLogMax) {
        m_ForceLogMax = magnitude;
        m_ForceLogWorst = name;
    }
}

// One summary every 500 ms instead of one line per body per frame.  The detail
// was useful exactly once; as a steady state it wrote ~2500 lines/second.
void FlexGravityMod::FlushForceLog() {
    if (m_ForceLogCount == 0) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    const bool due = !m_ForceLogValid ||
                     std::chrono::duration<float, std::milli>(now - m_ForceLogLast).count() >= 500.0f;
    if (!due) {
        return;
    }
    m_ForceLogLast = now;
    m_ForceLogValid = true;
    const float mean = m_ForceLogSum / static_cast<float>(m_ForceLogCount);
    LogInfo("Field force summary: %d application(s) in the last interval, mean |a|=%.3f, "
            "max |a|=%.3f on %s",
            m_ForceLogCount, mean, m_ForceLogMax, m_ForceLogWorst.c_str());
    m_ForceLogCount = 0;
    m_ForceLogSum = 0.0f;
    m_ForceLogMax = 0.0f;
    m_ForceLogWorst.clear();
}

void FlexGravityMod::CloseOverlayPerfWindow() {
    ++m_PerfWindowFrames;
    if (m_PerfWindowFrames < kPerfWindowFrames) {
        return;
    }
    const float inverse = 1.0f / static_cast<float>(m_PerfWindowFrames);
    for (int phase = 0; phase < PerfPhaseCount; ++phase) {
        m_PerfAverageMs[phase] = m_PerfFrameMs[phase] * inverse;
        m_PerfWindowPeakMs[phase] = m_PerfPeakMs[phase];
        m_PerfFrameMs[phase] = 0.0f;
        m_PerfPeakMs[phase] = 0.0f;
    }
    m_PerfAverageFrameGapMs = m_PerfFrameGapMs;
    m_PerfAverageRenderGapMs = m_PerfRenderGapMs;
    m_PerfAverageRenderFrames = m_PerfWindowRenderFrames;
    m_PerfWindowRenderFrames = 0;
    m_PerfWindowRebuildEquipotential = m_PerfRebuildEquipotentialCount;
    m_PerfWindowRebuildFieldLine = m_PerfRebuildFieldLineCount;
    m_PerfWindowExtraction = m_PerfExtractionCount;
    m_PerfRebuildEquipotentialCount = 0;
    m_PerfRebuildFieldLineCount = 0;
    m_PerfExtractionCount = 0;
    m_PerfWindowFrames = 0;
    ++m_PerfWindows;
}

// Everything below is per window (kPerfWindowFrames frames) unless it says
// otherwise.  The counters are per window too: "rebuilt 0 times in 120 frames"
// is the state a static camera has to reach.
void FlexGravityMod::PrintPerfStatus(IBML *bml) {
    (void) bml;
    const float renderFps =
            m_PerfAverageRenderGapMs > 0.01f ? 1000.0f / m_PerfAverageRenderGapMs : 0.0f;
    const float processFps = m_PerfAverageFrameGapMs > 0.01f ? 1000.0f / m_PerfAverageFrameGapMs : 0.0f;
    LogInfo("Perf: windows=%d windowFrames=%d render=%.2f ms (%.1f fps, %d frames) process=%.2f ms (%.1f/s)",
            m_PerfWindows, kPerfWindowFrames, m_PerfAverageRenderGapMs, renderFps,
            m_PerfAverageRenderFrames, m_PerfAverageFrameGapMs, processFps);
    LogInfo("Perf: total overlay=%.3f ms [peak %.3f] | updateEq=%.3f sampleEq=%.3f extractEq=%.3f "
            "rebuildEq=%.3f drawEq=%.3f",
            m_PerfAverageMs[PerfOverlayFrame], m_PerfWindowPeakMs[PerfOverlayFrame],
            m_PerfAverageMs[PerfUpdateEquipotentials], m_PerfAverageMs[PerfSampleEquipotentials],
            m_PerfAverageMs[PerfExtractEquipotentials], m_PerfAverageMs[PerfRebuildEquipotentials],
            m_PerfAverageMs[PerfDrawEquipotentials]);
    LogInfo("Perf: updateLines=%.3f reanchor=%.3f prune=%.3f trace=%.3f rebuildLines=%.3f "
            "drawLines=%.3f arrow=%.3f updateFields=%.3f",
            m_PerfAverageMs[PerfUpdateFieldLines], m_PerfAverageMs[PerfReanchorFieldLines],
            m_PerfAverageMs[PerfPruneFieldLines], m_PerfAverageMs[PerfTraceFieldLines],
            m_PerfAverageMs[PerfRebuildFieldLines], m_PerfAverageMs[PerfDrawFieldLines],
            m_PerfAverageMs[PerfDrawArrow], m_PerfAverageMs[PerfUpdateFields]);
    LogInfo("Perf: peaks drawEq=%.3f extractEq=%.3f trace=%.3f rebuildLines=%.3f drawLines=%.3f "
            "sampleEq=%.3f",
            m_PerfWindowPeakMs[PerfDrawEquipotentials], m_PerfWindowPeakMs[PerfExtractEquipotentials],
            m_PerfWindowPeakMs[PerfTraceFieldLines], m_PerfWindowPeakMs[PerfRebuildFieldLines],
            m_PerfWindowPeakMs[PerfDrawFieldLines], m_PerfWindowPeakMs[PerfSampleEquipotentials]);
    LogInfo("Perf: per %d frames rebuildEq=%d rebuildLines=%d extractions=%d",
            kPerfWindowFrames, m_PerfWindowRebuildEquipotential, m_PerfWindowRebuildFieldLine,
            m_PerfWindowExtraction);
#if !defined(FLEXGRAVITY_LEGACY_BML)
    LogInfo("Perf: lines=%zu pending=%d points=%d tris=%d levels=%d vertices=%d samples=%d/%zu",
            m_FieldLines.size(), m_FieldLinePending, m_FieldLinePoints, m_EquipotentialTriangles,
            m_EquipotentialLevels, m_OverlayVertices, m_EquipotentialSamples,
            m_Equipotentials.values.size());
    const char *sceneError = "-";
    if (m_SceneDraw && *m_SceneDraw->Error()) {
        sceneError = m_SceneDraw->Error();
    } else if (*m_SceneLineMesh.Error()) {
        sceneError = m_SceneLineMesh.Error();
    } else if (*m_SceneSurfaceMesh.Error()) {
        sceneError = m_SceneSurfaceMesh.Error();
    }
    LogInfo("Perf: sceneDraw=%s vertices=%d ms=%.3f drops=%d spacing=%.3f x%.2f sheets=%d "
            "fails=%d gaveUp=%d err=%s",
            m_UseSceneDraw ? "gpu" : "im", m_SceneDrawVertices, m_SceneDrawMs, m_FieldLineDrops,
            m_FieldLineSpacing,
            m_FieldLineNativeSpacing > 0.0f ? m_FieldLineSpacing / m_FieldLineNativeSpacing : 0.0f,
            core::kFieldLineSeedSheets, m_SceneDrawFailures, m_SceneDrawGaveUp ? 1 : 0, sceneError);
    // Every force channel is re-armed once per rendered frame.  If the engine consumes a
    // channel force once per physics step, a long frame leaves most steps without the
    // field force and the ball falls with the vanilla (0, -20, 0): that is the reported
    // "the gravity field stops working when it gets laggy".  Log the correlation so the
    // next session either confirms or rules it out.
    // A long frame means every physics step in it re-applies the value sampled at the
    // frame start.  That is one frame of staleness (zero order hold), not a magnitude
    // loss: measured 10 fps vs 264 fps with a uniform field, the applied acceleration
    // is identical.  Worth a line because it is the only frame-rate dependent part
    // left in the force path.
    if (m_PerfAverageRenderGapMs > 55.0f && !m_ForceChannels.empty()) {
        LogWarn("long frame %.1f ms: %zu force channel(s) use the value sampled at the frame "
                "start for every physics step of this frame (staleness <= 1 frame)",
                m_PerfAverageRenderGapMs, m_ForceChannels.size());
    }
    LogInfo("Perf: forces=%zu affected=%d channelsRebuilt=%d luts=%d gpuBatch=%d",
            m_ForceChannels.size(), m_LastAffectedCount < 0 ? 0 : m_LastAffectedCount,
            m_PendingChannelsRebuilt,
            (m_GpuCompute && m_GpuCompute->Ready()) ? m_GpuCompute->LatticeBuilds() : 0,
            m_GpuTraceBatchLines);
    LogInfo("Perf: projected lines=%d eq=%d lastTraceMs=%.2f eqLastBuildMs=%.2f band=%d..%d "
            "staged=%d lastRebuildMs=%.2f",
            m_FieldLineProjected, m_EqProjected, m_FieldLineLastTraceMs,
            m_Equipotentials.lastBuildMs, m_Equipotentials.bandFirst, m_Equipotentials.bandLast,
            m_SceneRebuildPending ? 1 : 0, m_SceneRebuildMs);
#else
    LogInfo("Perf: lines and equipotentials are BML+ only; this build has the arrow alone");
#endif
#if !defined(FLEXGRAVITY_LEGACY_BML)
    LogInfo("Perf: eq selected=%d drawn=%d clipReject=%d marginReject=%d emptyFrames=%d "
            "tris=%zu levels=%d",
            m_EqDiagSelected, m_EqDiagDrawn, m_EqDiagClipReject, m_EqDiagMarginReject,
            m_EqDiagEmptyFrames, m_Equipotentials.triangles.size() / 3, m_Equipotentials.levels);
#endif
    // The diagnostics describe "since the last report", which is what a manually
    // issued command is asking about.
    m_EqDiagSelected = 0;
    m_EqDiagDrawn = 0;
    m_EqDiagClipReject = 0;
    m_EqDiagMarginReject = 0;
    m_EqDiagEmptyFrames = 0;
    SendMessage("overlay perf written to ModLoader.log");
}
