#include "mod/FlexGravityMod.h"

#include <chrono>
#include <thread>

#include <imgui.h>

#include "core/FieldLines.h"
#include "viz/SceneDraw.h"

// Field line cache.
//
// The total field of a level is static: U regions, M/L/S sources and the vanilla
// gravity never move, so a traced field line stays valid for the whole level.
// Lines are therefore cached in world space and only added or dropped as the
// ball travels:
//   * the seed lattice is re-anchored to the ball when it moved a fraction of a
//     spacing or the local gravity direction turned noticeably;
//   * a seed that has a cached line within half a spacing reuses it, so normal
//     movement costs a few distance tests, not a single field evaluation;
//   * seeds without a cached line are traced, but only within a per-frame time
//     budget, so the first fill is spread over a handful of frames;
//   * lines that no longer reach the view sphere are dropped.

namespace {

float PointSegmentDistance(const VxVector &point, const VxVector &from, const VxVector &to) {
    const VxVector span = Subtract(to, from);
    const float lengthSquared = LengthSquared(span);
    if (!(lengthSquared > 1.0e-12f)) {
        return static_cast<float>(std::sqrt(LengthSquared(Subtract(point, from))));
    }
    float t = Dot(Subtract(point, from), span) / lengthSquared;
    t = (std::max)(0.0f, (std::min)(1.0f, t));
    return std::sqrt(LengthSquared(Subtract(point, Add(from, Scale(span, t)))));
}

// Douglas-Peucker: keeps the shape (corners survive) while dropping the points that a
// straight segment already covers.  The raw trace produces up to kFieldLineMaxSteps
// points per line, and storing a few hundred thousand of those is what would push a
// 32-bit process out of address space.
void SimplifyPolyline(std::vector<VxVector> &points, float tolerance, size_t maxPoints) {
    if (points.size() < 3 || !(tolerance > 0.0f)) {
        return;
    }
    std::vector<char> keep(points.size(), 0);
    keep.front() = 1;
    keep.back() = 1;
    std::vector<std::pair<size_t, size_t>> stack;
    stack.push_back({0, points.size() - 1});
    while (!stack.empty()) {
        const std::pair<size_t, size_t> range = stack.back();
        stack.pop_back();
        if (range.second <= range.first + 1) {
            continue;
        }
        float worst = 0.0f;
        size_t worstIndex = range.first;
        for (size_t index = range.first + 1; index < range.second; ++index) {
            const float distance =
                    PointSegmentDistance(points[index], points[range.first], points[range.second]);
            if (distance > worst) {
                worst = distance;
                worstIndex = index;
            }
        }
        if (worst > tolerance) {
            keep[worstIndex] = 1;
            stack.push_back({range.first, worstIndex});
            stack.push_back({worstIndex, range.second});
        }
    }
    std::vector<VxVector> reduced;
    reduced.reserve((std::min)(points.size(), maxPoints));
    for (size_t index = 0; index < points.size(); ++index) {
        if (keep[index]) {
            reduced.push_back(points[index]);
        }
    }
    // Still too many? Fall back to a uniform sample so the bound always holds.
    if (reduced.size() > maxPoints) {
        std::vector<VxVector> sampled;
        sampled.reserve(maxPoints);
        const double step = static_cast<double>(reduced.size() - 1) / static_cast<double>(maxPoints - 1);
        for (size_t index = 0; index < maxPoints; ++index) {
            const size_t source = (index + 1 == maxPoints)
                                          ? reduced.size() - 1
                                          : static_cast<size_t>(static_cast<double>(index) * step);
            sampled.push_back(reduced[(std::min)(source, reduced.size() - 1)]);
        }
        reduced.swap(sampled);
    }
    points.swap(reduced);
}

using Clock = std::chrono::steady_clock;

double MillisecondsSince(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

} // namespace

VxVector FlexGravityMod::EvaluateFieldThunk(void *context, const VxVector &point) {
    return static_cast<FlexGravityMod *>(context)->SampleFieldAtPoint(point);
}

void FlexGravityMod::DropFieldLines() {
    ++m_FieldLineEpoch;
    m_GpuInFlightLines.clear();
    m_FieldLines.clear();
    m_PendingFieldLines.clear();
    m_PendingCursor = 0;
    m_FieldLinesAnchored = false;
    m_FieldLinePruneValid = false;
    m_FieldLineSpacing = 0.0f;
    m_FieldLinePending = 0;
    m_FieldLineDrawn = 0;
    m_FieldLineVertices = 0;
    m_FieldLinePoints = 0;
    m_FieldLineProjected = 0;
    m_LineLocal.clear();
    m_LineScreen.clear();
    m_LineClip.clear();
    m_LineRuns.clear();
    m_LineCacheValid = false;
    ++m_FieldLineVersion;
    ++m_FieldLineDrops;
    if (m_FieldLineDrops % 60 == 0) {
        LogInfo("field lines: cache dropped %d times, last reason: %s", m_FieldLineDrops,
                m_FieldLineDropReason ? m_FieldLineDropReason : "-");
    }
}

// Rebuilds the flattened, batch-projected draw list.  Runs only when the traced
// geometry or the view changed: the projection is the expensive part, so a still
// camera reuses last frame's pixels and only re-emits the draw commands.
void FlexGravityMod::RebuildFieldLineDrawCache(CKRenderContext *renderContext, CK3dEntity *ball,
                                               const VxVector &camera) {
    FlexGravityMod::PhaseScope rebuildScope(*this, PerfRebuildFieldLines);
    ++m_PerfRebuildFieldLineCount;
    m_LineLocal.clear();
    m_LineRuns.clear();
    m_LineScreen.clear();
    m_LineClip.clear();
    m_FieldLineProjected = 0;
    m_LineCacheValid = false;

    if (m_FieldLines.empty()) {
        return;
    }

    const VxVector ballCentre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    const VxVector forward = Subtract(ballCentre, camera);
    const bool haveForward = LengthSquared(forward) > 0.0f;
    const float radiusSquared = m_DebugViewDistance * m_DebugViewDistance;
    const VxMatrix inverseBall = ball->GetInverseWorldMatrix();

    // Nearest lines first, so the point budget spends itself around the ball.
    m_FieldLineOrder.clear();
    m_FieldLineOrder.reserve(m_FieldLines.size());
    for (size_t index = 0; index < m_FieldLines.size(); ++index) {
        m_FieldLineOrder.emplace_back(LengthSquared(Subtract(m_FieldLines[index]->seed, camera)),
                                      index);
    }
    std::sort(m_FieldLineOrder.begin(), m_FieldLineOrder.end(),
              [](const std::pair<float, size_t> &left, const std::pair<float, size_t> &right) {
                  return left.first < right.first;
              });

    // Metres per pixel at one metre of distance (vertical 60 degree field of
    // view, refined by the real viewport height), used by the chord test below.
    const int viewportHeight = renderContext->GetHeight();
    const float pixelScale =
            2.0f * 0.577350f / (viewportHeight > 0 ? static_cast<float>(viewportHeight) : 720.0f);

    const int pointBudget = core::kFieldLinePointBudget;
    int runBegin = 0;
    int runCount = 0;
    bool budgetSpent = false;
    const auto closeRun = [&]() {
        if (runCount >= 2) {
            LineRun run;
            run.begin = runBegin;
            run.count = runCount;
            m_LineRuns.push_back(run);
        }
        runCount = 0;
    };
    const auto emit = [&](const VxVector &world) {
        if (static_cast<int>(m_LineLocal.size()) >= pointBudget) {
            budgetSpent = true;
            return;
        }
        if (runCount == 0) {
            runBegin = static_cast<int>(m_LineLocal.size());
        }
        // The engine projects through the ball's matrix, so world points have to be
        // handed over in the ball's space (the inverse cancels out inside).
        m_LineLocal.push_back(inverseBall * world);
        ++runCount;
    };

    // Chord simplification in world space.  Emitting every traced point filled the
    // whole point budget with the lines nearest the camera, so the rest of the
    // screen stayed empty and the coverage was visibly uneven.  A point that stays
    // within kFieldLineChordPixels of the chord it would replace costs a pixel and
    // buys nothing, so it is dropped; a straight run collapses to its two ends.
    const auto deviation = [](const VxVector &point, const VxVector &from, const VxVector &to) {
        const VxVector span = Subtract(to, from);
        const float lengthSquared = LengthSquared(span);
        if (!(lengthSquared > 1.0e-12f)) {
            return std::sqrt(LengthSquared(Subtract(point, from)));
        }
        float t = core::Dot(Subtract(point, from), span) / lengthSquared;
        t = (std::max)(0.0f, (std::min)(1.0f, t));
        return std::sqrt(LengthSquared(Subtract(point, Add(from, Scale(span, t)))));
    };

    for (const auto &entry : m_FieldLineOrder) {
        if (budgetSpent) {
            break;
        }
        const auto &line = m_FieldLines[entry.second];
        if (line->points.size() < 2) {
            continue;
        }
        VxVector kept(0.0f, 0.0f, 0.0f);
        VxVector held(0.0f, 0.0f, 0.0f);
        bool haveKept = false;
        bool haveHeld = false;
        for (const VxVector &point : line->points) {
            if (LengthSquared(Subtract(point, camera)) > radiusSquared ||
                (haveForward && core::Dot(Subtract(point, camera), forward) <= 0.0f)) {
                if (haveHeld) {
                    emit(held);
                    haveHeld = false;
                }
                closeRun();
                haveKept = false;
                continue;
            }
            if (!haveKept) {
                emit(point);
                kept = point;
                haveKept = true;
                continue;
            }
            if (!haveHeld) {
                held = point;
                haveHeld = true;
                continue;
            }
            const float distance = std::sqrt(LengthSquared(Subtract(held, camera)));
            const float tolerance =
                    core::kFieldLineChordPixels * pixelScale * (distance > 1.0f ? distance : 1.0f);
            if (deviation(held, kept, point) <= tolerance) {
                held = point;
                continue;
            }
            emit(held);
            kept = held;
            held = point;
            if (budgetSpent) {
                break;
            }
        }
        if (haveHeld) {
            emit(held);
        }
        closeRun();
    }

    if (m_LineLocal.empty()) {
        return;
    }

    ProjectBatch(renderContext, ball, m_LineLocal.data(), m_LineLocal.size(), m_LineScreen, m_LineClip);
    if (m_LineScreen.size() != m_LineLocal.size()) {
        m_LineScreen.clear();
        m_LineClip.clear();
        m_LineRuns.clear();
        return;
    }
    m_FieldLineProjected = static_cast<int>(m_LineScreen.size());
    m_LineCacheValid = true;
}

void FlexGravityMod::UpdateFieldLines() {
    if (m_FieldLineIdleLogCooldown > 0) {
        --m_FieldLineIdleLogCooldown;
    }
    const auto noteIdle = [this](const char *reason) {
        if (m_FieldLineDropReason != reason) {
            m_FieldLineDropReason = reason;
            LogInfo("field lines: idle (%s)", reason);
        }
    };
    if (!m_EnableFieldLines || !m_DebugMode) {
        noteIdle("field lines or debug mode off");
        if (!m_FieldLines.empty()) {
            m_FieldLineDropReason = "settings off";
            DropFieldLines();
        }
        return;
    }

    CKRenderContext *renderContext = m_BML ? m_BML->GetRenderContext() : nullptr;
    CK3dEntity *ball = FindActiveBall();
    if (!renderContext || !ball) {
        noteIdle(!renderContext ? "no render context" : "no active ball");
        if (!m_FieldLines.empty()) {
            m_FieldLineDropReason = "no ball or context";
            DropFieldLines();
        }
        return;
    }

    const VxVector centre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    VxVector gravity = SampleFieldAtPoint(centre);
    float magnitude = std::sqrt(LengthSquared(gravity));
    // A field null at the ball (spawn point, 0 g region) used to stop the overlay entirely.
    // The magnitude only scales the spacing, and the seed lattice is world-absolute, so
    // fall back to the camera's field and finally to the reference magnitude instead of
    // drawing nothing.
    if (!(magnitude > core::kFieldLineMinMagnitude)) {
        const VxVector cameraGravity = SampleFieldAtPoint(CameraPosition(renderContext));
        const float cameraMagnitude = std::sqrt(LengthSquared(cameraGravity));
        if (cameraMagnitude > core::kFieldLineMinMagnitude) {
            gravity = cameraGravity;
            magnitude = cameraMagnitude;
        } else {
            magnitude = core::kFieldLineReferenceGravity;
        }
    }
    VxVector normal(0.0f, 0.0f, 0.0f);
    if (!(m_FieldLineDensity > 1.0e-3f) || !(m_DebugViewDistance > 1.0e-3f)) {
        // Silently returning here is how "no lines at all" looked from the outside: the
        // density/view distance only showed up as spacing=0.000 in the perf line.
        if (m_FieldLineIdleLogCooldown <= 0) {
            m_FieldLineIdleLogCooldown = 240;
            LogInfo("field lines: idle (|g|=%.3f density=%.2f view=%.1f at the ball)", magnitude,
                    static_cast<double>(m_FieldLineDensity),
                    static_cast<double>(m_DebugViewDistance));
        }
        m_FieldLineDropReason = "weak field or bad settings";
        if (!m_FieldLines.empty()) {
            m_FieldLineDropReason = "weak or null field at the ball";
            DropFieldLines();
        }
        return;
    }

    // Spacing in world units: one line per metre at density 100 and |g| = 20.
    // Clamped at both ends: near a field null |g| approaches zero and this would
    // diverge, and above a fraction of the view distance the lattice degenerates
    // into a handful of lines with an arbitrary origin.
    const float rawSpacing = (core::kFieldLineDensityScale / m_FieldLineDensity) *
                             std::sqrt(core::kFieldLineReferenceGravity / magnitude);
    if (!(rawSpacing > 1.0e-3f)) {
        return;
    }
    const float maximumSpacing =
            (std::max)(core::kFieldLineMinSpacing,
                       core::kFieldLineMaxSpacingFraction * m_DebugViewDistance);
    const float spacing = (std::max)(core::kFieldLineMinSpacing,
                                     (std::min)(rawSpacing, maximumSpacing));

    // The seed lattice is widened by the safety limit inside ReanchorFieldLines, so
    // the spacing recorded for the drift test has to be the widened one.  It used to
    // be the raw figure: a strong source recorded 1.07 m, the field then softened to
    // 4.16 m, the ratio crossed the 2x drift band and every frame dropped and rebuilt
    // the whole lattice (measured: lines=30000, pending=18768, trace peak 15.3 ms,
    // render 8.95 ms / 111 fps).
    const float spawnRadius = m_DebugViewDistance * 1.05f;
    // Number of canonical sheets that span the view volume (keep in sync with
    // ReanchorFieldLines, which derives the same figure from the frame normal).
    const float sheetGap = (std::max)(1.0f, core::kFieldLineSheetGapFactor * m_DebugViewDistance);
    const int sheets = (std::max)(1, static_cast<int>(std::ceil(2.0f * spawnRadius / sheetGap)) + 1);
    // The per-sheet seed budget follows the line budget: a fixed constant silently
    // widened every density above ~24 to the same spacing, which is why the density
    // setting looked like it did nothing.
    const int perSheetLimit = (std::max)(1, FieldLineCap() / sheets);
    const float seedLimitSpacing =
            std::sqrt(3.14159265f * spawnRadius * spawnRadius / static_cast<float>(perSheetLimit));
    const float effectiveSpacing = (std::max)(spacing, seedLimitSpacing);

    // A density or view-distance edit must take effect immediately: the cached
    // lines belong to the old lattice.  A wobble of |g| must NOT: a traced line
    // is static world geometry, and dropping the whole cache because the native
    // spacing drifted by 1% re-anchored thousands of lines on almost every frame
    // while the ball rolled through a source field (measured: 13.9 ms/frame,
    // 89% of the frame).  Only a real edit or a large drift rebuilds.
    const bool settingsChanged =
            m_FieldLinesAnchored && (m_FieldLineBuiltDensity != m_FieldLineDensity ||
                                     m_FieldLineBuiltViewDistance != m_DebugViewDistance);
    // Hysteresis, not a tolerance: in a strong gradient a +-25% band tripped on
    // almost every frame, and every trip threw away the traced lines and started
    // the fill again (measured: 124 lines, trace burning 3.7 ms/frame).  A traced
    // line is static world geometry, so only a real settings edit or a spacing that
    // doubled or halved is worth rebuilding.
    // Compare like with like: the lattice is built on the *effective* spacing (the raw
    // one widened by the seed limit), so testing the raw figure against it reported a
    // drift on every single frame once a strong source pushed the raw spacing below the
    // widening floor (measured: "cache dropped 60 times/s, last reason: spacing drift",
    // lines=4001, pending=3905, vertices=338: the lines never had time to exist).
    if (m_FieldLineDropCooldown > 0) {
        --m_FieldLineDropCooldown;
    }
    const bool spacingDrifted =
            m_FieldLinesAnchored && m_FieldLineNativeSpacing > 0.0f &&
            (effectiveSpacing > m_FieldLineNativeSpacing * core::kFieldLineSpacingDriftUp ||
             effectiveSpacing < m_FieldLineNativeSpacing * core::kFieldLineSpacingDriftDown);
    if (settingsChanged || (spacingDrifted && m_FieldLineDropCooldown == 0)) {
        FlexGravityMod::PhaseScope dropScope(*this, PerfReanchorFieldLines);
        m_FieldLineDropReason = settingsChanged ? "density/view distance edited" : "spacing drift";
        DropFieldLines();
        // A rebuild this expensive must not repeat within a second even if the
        // measurement says it should: that is how the 60 drops/s loop started.
        m_FieldLineDropCooldown = 60;
    }

    const VxVector camera = CameraPosition(renderContext);
    // Re-anchoring has to reuse the spacing the cache was built with: a lattice
    // on a different spacing interleaves with the existing lines instead of
    // matching them.
    const float latticeSpacing = m_FieldLinesAnchored && m_FieldLineNativeSpacing > 0.0f
                                         ? m_FieldLineNativeSpacing
                                         : effectiveSpacing;
    const float moved = std::sqrt(LengthSquared(Subtract(centre, m_FieldLineOrigin)));
    // The seed lattice lives in a fixed frame.  It used to be rebuilt from the live
    // gravity direction on every re-anchor, so rolling rotated the whole lattice by a
    // few degrees each time; the rotated seeds landed metres away from the existing
    // ones, matched nothing in the bucket grid and were created as new lines.  Measured
    // after 30 s of rolling: lines=58493 where the lattice asks for ~2600 at
    // spacing=6.28 -- 22x duplicates.  A frame that turns further than the reset angle
    // therefore restarts the cache (once, with the old buffer still on screen) instead
    // of rotating it.
    // The lattice is world-absolute (see ReanchorFieldLines), so nothing here depends
    // on the ball's gravity direction any more: a rotating basis used to move every
    // seed by up to viewDistance x the turn angle, which duplicated lines, and the
    // 30 degree reset that fought that duplication dropped the cache 211 times in one
    // session ("the picture jumps").
    if (!m_FieldLinesAnchored || moved > core::kFieldLineReanchorFraction * latticeSpacing) {
        m_FieldLineNativeSpacing = latticeSpacing;
        m_FieldLineBuiltDensity = m_FieldLineDensity;
        m_FieldLineBuiltViewDistance = m_DebugViewDistance;
        FlexGravityMod::PhaseScope reanchorScope(*this, PerfReanchorFieldLines);
        ReanchorFieldLines(centre, normal, camera, latticeSpacing);
    }

    if (!m_GpuTraceTested && m_Scan.ran) {
        m_GpuTraceTested = true;
        RunGpuTraceSelfTest();
    }

    TracePendingFieldLines();

    // Dropping is cheap but not free, so it happens only when the camera moved
    // a noticeable fraction of a cell.
    if (!m_FieldLinePruneValid ||
        LengthSquared(Subtract(camera, m_FieldLinePruneCamera)) >
                (0.20f * spacing) * (0.20f * spacing)) {
        PruneFieldLines(camera);
    }
}

void FlexGravityMod::ReanchorFieldLines(const VxVector &origin, const VxVector &normal,
                                        const VxVector &camera, float spacing) {
    // World-absolute seed lattice.  The sheets are the world planes y = k * gap and the
    // in-plane lattice is the world grid (i * spacing, j * spacing), so a seed is a pure
    // function of its position: the same point in space is always the same seed, no
    // matter where the ball is or which way gravity points.  The ball only decides which
    // seeds are inside the view sphere.
    (void)normal;
    const VxVector axisU(1.0f, 0.0f, 0.0f);
    const VxVector axisV(0.0f, 0.0f, 1.0f);
    const VxVector sheetNormal(0.0f, 1.0f, 0.0f);

    // Seeds on the lattice that land inside the view sphere.  A seed slightly
    // outside is still useful (its line may cross the sphere), so the lattice
    // reaches a little past the sphere and only the very ends are unused.
    const float spawnRadius = m_DebugViewDistance * 1.05f;
    const float spawnRadiusSquared = spawnRadius * spawnRadius;

    // A dense setting and a large view distance would ask for tens of thousands
    // of lines.  Widen the spacing until the lattice fits the safety limit;
    // only a pathological setting ever reaches this, and the analytic bound
    // keeps the lattice loops below from growing out of hand.
    // Canonical sheet planes: they sit at whole multiples of the gap along the frame
    // normal, so the seed set is the same world lattice points whatever the ball's
    // position.  (Formerly the three sheets were placed relative to the ball, which
    // made the plane set slide along the normal and re-seed the same volume over and
    // over: that plus the rotating basis is where the 22x duplicate count came from.)
    const float sheetGap = (std::max)(1.0f, core::kFieldLineSheetGapFactor * m_DebugViewDistance);
    const float originN = core::Dot(origin, sheetNormal);
    const int firstPlane = static_cast<int>(std::floor((originN - spawnRadius) / sheetGap));
    const int lastPlane = static_cast<int>(std::ceil((originN + spawnRadius) / sheetGap));
    const int sheets = (std::max)(1, lastPlane - firstPlane + 1);
    const int perSheetLimit = (std::max)(1, FieldLineCap() / sheets);
    const float minimumSpacing =
            std::sqrt(3.14159265f * spawnRadius * spawnRadius / static_cast<float>(perSheetLimit));
    if (spacing < minimumSpacing) {
        spacing = minimumSpacing;
    }
    const int half = static_cast<int>(std::ceil(m_DebugViewDistance / spacing)) + 1;

    // World-anchored seed lattice.  Seeds used to be built straight from the ball
    // centre, so every re-anchor (0.3 x spacing of travel) produced a lattice
    // offset by an arbitrary fraction of a spacing; roughly half of the seeds
    // then found no line nearby and a new one was created for them.  Rolling
    // around therefore piled up duplicates (measured: 2312 -> 7658 lines with
    // 4891 still untraced after 18 s) and the overlay never caught up.  Anchoring
    // the in-plane coordinates to multiples of the spacing makes the seed set
    // identical under translation: only the ring of newly visible seeds is new.
    // (the per-sheet anchors are computed inside the sheet loop below)

    m_FieldLineOrigin = origin;
    m_FieldLineNormal = normal;
    m_FieldLineAxisU = axisU;
    m_FieldLineAxisV = axisV;
    m_FieldLineSpacing = spacing;
    m_FieldLinesAnchored = true;

    const float matchRadius = spacing * core::kFieldLineMatchFraction;
    const float matchRadiusSquared = matchRadius * matchRadius;

    // Seed-to-line matching used to be "for every seed, scan every line": at a
    // dense setting that is seeds x lines distance tests per re-anchor (millions,
    // tens of milliseconds).  Bucket the existing lines by position once and
    // only look at the 27 buckets around a seed.
    const float bucketSize = matchRadius > 1.0e-4f ? matchRadius : 1.0e-4f;
    std::unordered_map<long long, std::vector<const TracedFieldLine *>> buckets;
    buckets.reserve(m_FieldLines.size() * 2 + 16);
    const auto bucketKey = [](int x, int y, int z) {
        return static_cast<long long>(x) * 73856093LL ^ static_cast<long long>(y) * 19349663LL ^
               static_cast<long long>(z) * 83492791LL;
    };
    for (const auto &line : m_FieldLines) {
        const int bx = static_cast<int>(std::floor(line->seed.x / bucketSize));
        const int by = static_cast<int>(std::floor(line->seed.y / bucketSize));
        const int bz = static_cast<int>(std::floor(line->seed.z / bucketSize));
        buckets[bucketKey(bx, by, bz)].push_back(line.get());
    }

    for (int plane = firstPlane; plane <= lastPlane; ++plane) {
        // Parallel sheets spread through the view volume, so the lines cover the
        // screen instead of one band.  Each sheet is its own world-anchored grid.
        // Plane k is the world plane y = k * gap, independent of the ball.
        const float sheetOffset = static_cast<float>(plane) * sheetGap - originN;
        const VxVector sheetOrigin = Add(origin, Scale(sheetNormal, sheetOffset));
        const float sheetOriginU = core::Dot(sheetOrigin, axisU);
        const float sheetOriginV = core::Dot(sheetOrigin, axisV);
        const int sheetBaseU = static_cast<int>(std::floor(sheetOriginU / spacing));
        const int sheetBaseV = static_cast<int>(std::floor(sheetOriginV / spacing));
    for (int along = -half; along <= half; ++along) {
        for (int across = -half; across <= half; ++across) {
            // Round((baseU + along) * spacing) - originU cancels the ball's own
            // position, so the seed coordinates stay on the world-anchored grid.
            const float offsetU = static_cast<float>(sheetBaseU + along) * spacing - sheetOriginU;
            const float offsetV = static_cast<float>(sheetBaseV + across) * spacing - sheetOriginV;
            const VxVector seed = Add(sheetOrigin, Add(Scale(axisU, offsetU), Scale(axisV, offsetV)));
            if (LengthSquared(Subtract(seed, camera)) > spawnRadiusSquared) {
                continue;
            }

            bool served = false;
            const int sx = static_cast<int>(std::floor(seed.x / bucketSize));
            const int sy = static_cast<int>(std::floor(seed.y / bucketSize));
            const int sz = static_cast<int>(std::floor(seed.z / bucketSize));
            for (int dz = -1; dz <= 1 && !served; ++dz) {
                for (int dy = -1; dy <= 1 && !served; ++dy) {
                    for (int dx = -1; dx <= 1 && !served; ++dx) {
                        const auto bucket = buckets.find(bucketKey(sx + dx, sy + dy, sz + dz));
                        if (bucket == buckets.end()) {
                            continue;
                        }
                        for (const TracedFieldLine *line : bucket->second) {
                            if (LengthSquared(Subtract(line->seed, seed)) <= matchRadiusSquared) {
                                served = true;
                                break;
                            }
                        }
                    }
                }
            }
            if (served) {
                continue;
            }

            // Backpressure: seeding stops while the tracer is behind, otherwise a long
            // jump queues tens of thousands of lines that are not on screen yet.  The
            // anchor bookkeeping above still runs, so the lattice stays aligned.
            if (static_cast<int>(m_FieldLines.size()) >= FieldLineCap() ||
                static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor) >
                        (m_GpuTracePassed ? core::kFieldLineMaxPendingGpu
                                          : core::kFieldLineMaxPending)) {
                ++m_FieldLineSeedSkips;
                continue;
            }
            auto line = std::make_unique<TracedFieldLine>();
            line->seed = seed;
            m_PendingFieldLines.push_back(line.get());
            m_FieldLines.push_back(std::move(line));
        }
    }
    }

    m_FieldLinePending = static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor);
    if (m_FieldLineSeedSkips >= 500) {
        LogInfo("field lines: cap reached, %d seeds skipped (lines=%zu max=%d pending=%d)",
                m_FieldLineSeedSkips, m_FieldLines.size(), FieldLineCap(),
                static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor));
        m_FieldLineSeedSkips = 0;
    }
}

// Traces one batch of pending field lines on the D3D11 device.
//
// The GPU works from a 48^3 gradient lattice of the exact field, so the result is an
// approximation; the batch is therefore gated: one seed of the first batch is also
// traced with the same fixed-step scheme on the CPU, and a large disagreement turns
// the GPU path off instead of quietly changing the picture.
// The line count is not limited by a magic number but by memory: every line keeps up
// to kFieldLineStoredPoints points and the mod runs inside a 32-bit process, so the
// budget is expressed in bytes and converted here.  On the CPU tracer the old, small
// figure stays because a CPU trace at 200k lines is not reachable anyway.
int FlexGravityMod::FieldLineCap() const {
    if (!m_GpuTracePassed) {
        return static_cast<int>(core::kFieldLineMaxLines);
    }
    const size_t bytesPerLine = core::kFieldLineStoredPoints * sizeof(VxVector) + 64;
    const int byBudget = static_cast<int>(core::kFieldLineBudgetBytes / bytesPerLine);
    return (std::max)(1, (std::min)(byBudget, static_cast<int>(core::kFieldLineMaxLinesHard)));
}

bool FlexGravityMod::GpuTraceBatch(const VxVector &camera) {
    if (m_GpuTraceFailed || !m_GpuCompute || !m_GpuCompute->Ready()) {
        return false;
    }
    // Two-stage pipeline: the batch submitted on the previous frame is collected first
    // (the GPU has had a whole frame, so the readback does not wait), then a new one is
    // submitted.  Throughput is therefore one batch per frame with no stall, instead of
    // one blocking batch per frame.
    if (m_GpuCompute->HasPending()) {
        if (m_GpuTraceBatches % 240 == 0) {
            LogInfo("field lines: gpu collect (in flight=%zu, batches=%d, luts=%d)",
                    m_GpuInFlightLines.size(), m_GpuTraceBatches, m_GpuCompute->LatticeBuilds());
        }
        if (!CollectGpuBatch(camera)) {
            return true; // still in flight, nothing to do yet
        }
    }
    // 1.6x the view distance: the lattice is rebuilt whenever the box leaves the cached
    // one, and the wider box makes those rebuilds rare.
    const float half = (m_DebugViewDistance > 1.0f ? m_DebugViewDistance : 1.0f) * 1.6f;
    const VxVector boxMin(camera.x - half, camera.y - half, camera.z - half);
    const VxVector boxMax(camera.x + half, camera.y + half, camera.z + half);
    const GpuCompute::Sampler sample = [this](const VxVector &point) {
        return SampleFieldAtPoint(point);
    };
    // Never trace against a lattice that is being rebuilt (the bound texture describes the
    // previous box, so samples would be taken in the wrong place), but keep *pumping* the
    // build: Submit is the only other place that advances it, and Submit is skipped while
    // the lattice is not ready.  Waiting without pumping is a deadlock -- it left the
    // queue at lines=4404 pending=4404 and drew nothing at all.
    if (!m_GpuCompute->LatticeReady()) {
        m_GpuCompute->PumpLattice(sample, boxMin, boxMax);
        return true;
    }
    const int pending = static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor);
    if (pending <= 0) {
        return false;
    }
    const int batch = (std::min)(pending, m_GpuTraceBatchLines);
    const int steps = core::kFieldLineMaxSteps;
    std::vector<VxVector> seeds(static_cast<size_t>(batch));
    for (int index = 0; index < batch; ++index) {
        seeds[static_cast<size_t>(index)] =
                m_PendingFieldLines[m_PendingCursor + static_cast<size_t>(index)]->seed;
    }

    if (!m_GpuCompute->Submit(sample, boxMin, boxMax, seeds, core::kFieldLineStep, steps)) {
        return false;
    }
    // The batch belongs to the GPU now: hold the lines it covers and advance the queue.
    m_GpuInFlightLines.assign(
            m_PendingFieldLines.begin() + static_cast<std::ptrdiff_t>(m_PendingCursor),
            m_PendingFieldLines.begin() + static_cast<std::ptrdiff_t>(m_PendingCursor + batch));
    m_GpuInFlightEpoch = m_FieldLineEpoch;
    m_PendingCursor += static_cast<size_t>(batch);
    m_FieldLinePending = static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor);
    if (m_PendingCursor >= m_PendingFieldLines.size()) {
        m_PendingFieldLines.clear();
        m_PendingCursor = 0;
        m_FieldLinePending = 0;
    }
    return true;
}

// Finishes the batch that was submitted on the previous frame.
bool FlexGravityMod::CollectGpuBatch(const VxVector &camera) {
    std::vector<VxVector> points;
    int seedCount = 0;
    int steps = 0;
    const auto start = Clock::now();
    if (!m_GpuCompute->Collect(points, seedCount, steps)) {
        return false;
    }
    m_GpuTraceBatchMs = static_cast<float>(MillisecondsSince(start));
    const int batch = seedCount;
    if (batch <= 0 || steps <= 0) {
        m_GpuInFlightLines.clear();
        return true;
    }
    if (m_GpuInFlightEpoch != m_FieldLineEpoch ||
        static_cast<int>(m_GpuInFlightLines.size()) != batch ||
        static_cast<int>(points.size()) != batch * steps) {
        // The lines were dropped while the batch was in flight (settings edit, level
        // change): the result no longer belongs to anything.
        m_GpuInFlightLines.clear();
        return true;
    }
    const int latticeBuildsBefore = m_GpuCompute->LatticeBuilds();
    (void)latticeBuildsBefore;

    // Gate: compare one seed against the same fixed-step scheme on the exact field.
    if (!m_GpuTraceGateChecked) {
        m_GpuTraceGateChecked = true;
        const auto direction = [this](const VxVector &point) {
            const VxVector gradient = SampleFieldAtPoint(point);
            const float length = std::sqrt(LengthSquared(gradient));
            if (!(length > core::kFieldLineMinMagnitude)) {
                return VxVector(0.0f, 0.0f, 0.0f);
            }
            return Scale(gradient, 1.0f / length);
        };
        VxVector position = m_GpuInFlightLines.front()->seed;
        double sum = 0.0;
        int compared = 0;
        const int compareSteps = (std::min)(steps, 64);
        for (int index = 0; index < compareSteps; ++index) {
            const VxVector k1 = direction(position);
            const VxVector k2 = direction(Add(position, Scale(k1, core::kFieldLineStep * 0.5f)));
            const VxVector k3 = direction(Add(position, Scale(k2, core::kFieldLineStep * 0.5f)));
            const VxVector k4 = direction(Add(position, Scale(k3, core::kFieldLineStep)));
            position = Add(position, Scale(Add(Add(k1, Scale(k2, 2.0f)),
                                              Add(Scale(k3, 2.0f), k4)),
                                          core::kFieldLineStep / 6.0f));
            const VxVector &gpuPoint = points[static_cast<size_t>(index)];
            sum += std::sqrt(LengthSquared(Subtract(gpuPoint, position)));
            ++compared;
        }
        const double mean = compared > 0 ? sum / static_cast<double>(compared) : 1.0e9;
        m_GpuTracePassed = mean <= static_cast<double>(core::kGpuTraceValidationTolerance);
        LogWarn("gpu trace: gate mean deviation %.3f m (limit %.2f) -> %s", mean,
                  static_cast<double>(core::kGpuTraceValidationTolerance),
                  m_GpuTracePassed ? "using the GPU tracer" : "staying on the CPU tracer");
        if (!m_GpuTracePassed) {
            m_GpuTraceFailed = true;
            return false;
        }
    }

    const float boundsRadius = m_DebugViewDistance * core::kFieldLineTraceMargin;
    const float boundsSquared = boundsRadius * boundsRadius;
    for (int index = 0; index < batch; ++index) {
        TracedFieldLine *line = m_GpuInFlightLines[static_cast<size_t>(index)];
        line->points.clear();
        line->points.reserve(static_cast<size_t>(steps));
        for (int step = 0; step < steps; ++step) {
            const VxVector &point =
                    points[static_cast<size_t>(index) * steps + static_cast<size_t>(step)];
            // Same bound the CPU tracer stops on, applied afterwards.
            if (LengthSquared(Subtract(point, camera)) > boundsSquared) {
                break;
            }
            line->points.push_back(point);
        }
        if (line->points.size() < 2) {
            line->empty = true;
            line->points.clear();
        } else {
            SimplifyPolyline(line->points, core::kFieldLineStoredTolerance * m_DebugViewDistance,
                             core::kFieldLineStoredPoints);
        }
        ++m_FieldLineTraced;
    }
    m_GpuInFlightLines.clear();
    ++m_GpuTraceBatches;
    // A batch that rebuilt the lattice pays ~11 ms for 110k field samples, which says
    // nothing about the trace itself: counting it collapsed the batch from 256 to 32 and
    // the queue never drained (pending pinned at the backpressure limit).
    const bool rebuiltLattice = m_GpuCompute->LatticeBuilds() != latticeBuildsBefore;
    if (!rebuiltLattice && m_GpuTraceBatchMs > core::kGpuTraceBatchSlowMs &&
        m_GpuTraceBatchLines > 32) {
        if (++m_GpuTraceSlowBatches >= 2) {
            m_GpuTraceSlowBatches = 0;
            m_GpuTraceBatchLines /= 2;
            LogInfo("gpu trace: two slow batches (last %.1f ms), halving to %d", m_GpuTraceBatchMs,
                    m_GpuTraceBatchLines);
        }
    } else if (!rebuiltLattice) {
        m_GpuTraceSlowBatches = 0;
        if (m_GpuTraceBatchMs < 4.0f && m_GpuTraceBatchLines < core::kGpuTraceBatchLines) {
            m_GpuTraceBatchLines = (std::min)(core::kGpuTraceBatchLines, m_GpuTraceBatchLines * 2);
        }
    }
    ++m_FieldLineVersion;
    return true;
}

void FlexGravityMod::TracePendingFieldLines() {
    FlexGravityMod::PhaseScope traceScope(*this, PerfTraceFieldLines);
    if (m_PendingCursor >= m_PendingFieldLines.size()) {
        m_PendingFieldLines.clear();
        m_PendingCursor = 0;
        m_FieldLinePending = 0;
        // The batch the GPU is still tracing must be collected even when the queue is
        // empty -- otherwise the last batch of every fill is never picked up, the GPU
        // stays "busy" forever and no line is ever drawn again (that is the "no lines at
        // all" regression of the pipeline change).
        if (m_GpuCompute && m_GpuCompute->HasPending()) {
            CKRenderContext *renderContext = m_BML ? m_BML->GetRenderContext() : nullptr;
            if (renderContext) {
                CollectGpuBatch(CameraPosition(renderContext));
            }
        }
        return;
    }

    CKRenderContext *renderContext = m_BML ? m_BML->GetRenderContext() : nullptr;
    if (!renderContext) {
        return;
    }
    const VxVector camera = CameraPosition(renderContext);

    // GPU first: one dispatch plus one readback per batch instead of four field
    // evaluations per step per line.  The batch validates itself and falls back.
    if (GpuTraceBatch(camera)) {
        m_FieldLineLastTraceMs = m_GpuTraceBatchMs;
        return;
    }

    core::FieldLineOptions options;
    options.step = core::kFieldLineStep;
    // Bounded by the view sphere as well: a line that stays inside the bounds can
    // still wander for a long time, and every extra step is four field evaluations.
    const float traceReach = m_DebugViewDistance * core::kFieldLineTraceMargin * 2.0f;
    const int reachSteps =
            static_cast<int>(std::ceil(traceReach / (core::kFieldLineStep * 4.0f)));
    options.maxSteps = (std::max)(16, (std::min)(core::kFieldLineMaxSteps, reachSteps));
    options.minMagnitude = core::kFieldLineMinMagnitude;
    options.boundsCenter = camera;
    options.boundsRadius = m_DebugViewDistance * core::kFieldLineTraceMargin;

    // Catching up (a fresh anchor: everything is pending) may spend twice the
    // steady-state budget, so the first fill finishes in a second or two instead
    // of creeping in at the same rate as the trickle of newly visible seeds.
    const bool catchingUp =
            static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor) > 64;
    const float budgetSeconds = catchingUp ? core::kFieldLineFirstFillBudgetSeconds
                                           : core::kFieldLineFrameBudgetSeconds;

    const auto start = Clock::now();
    bool geometryChanged = false;

    // Tracing is pure math over read-only level data and each line owns its own
    // output, so a batch of pending lines can be split over worker threads.  The
    // batch is capped, so the parallel burst never turns into a multi-second hitch.
    const unsigned int hardware = std::thread::hardware_concurrency();
    const int workers = static_cast<int>((std::min)(4u, (std::max)(1u, hardware)));
    const size_t remaining = m_PendingFieldLines.size() - m_PendingCursor;
    if (workers > 1 && remaining >= 16) {
        // Size the batch from what a line actually costs.  A fixed batch of 96 spent
        // 12 ms per frame in a dense level, because every line is a real ODE.
        const float budgetMs = budgetSeconds * 1000.0f;
        const float perLine = m_TraceBatchMsPerLine > 0.01f ? m_TraceBatchMsPerLine : 0.05f;
        const int affordable =
                static_cast<int>(budgetMs / perLine * static_cast<float>(workers)) + 1;
        const size_t batchLimit = static_cast<size_t>(
                (std::max)(8, (std::min)(core::kFieldLineParallelBatch, affordable)));
        const size_t batch = (std::min)(remaining, batchLimit);
        const size_t chunk = (std::max)(static_cast<size_t>(1), batch / static_cast<size_t>(workers));
        std::vector<std::vector<VxVector>> scratch(static_cast<size_t>(workers));
        std::vector<char> produced(static_cast<size_t>(workers), 0);
        std::vector<std::thread> threads;
        threads.reserve(static_cast<size_t>(workers));
        const size_t batchEnd = m_PendingCursor + batch;
        for (int worker = 0; worker < workers; ++worker) {
            const size_t begin = m_PendingCursor + chunk * static_cast<size_t>(worker);
            if (begin >= batchEnd) {
                break;
            }
            const size_t end = worker + 1 == workers
                                       ? batchEnd
                                       : (std::min)(begin + chunk, batchEnd);
            threads.emplace_back([&, begin, end, worker]() {
                std::vector<VxVector> &out = scratch[static_cast<size_t>(worker)];
                for (size_t index = begin; index < end; ++index) {
                    TracedFieldLine *pending = m_PendingFieldLines[index];
                    if (!pending) {
                        continue;
                    }
                    if (!core::TraceFieldLine(pending->seed, &FlexGravityMod::EvaluateFieldThunk,
                                              this, options, out)) {
                        pending->empty = true;
                        out.clear();
                        continue;
                    }
                    pending->points = out;
                    if (!pending->points.empty()) {
                        produced[static_cast<size_t>(worker)] = 1;
                    }
                }
            });
        }
        for (std::thread &thread : threads) {
            thread.join();
        }
        m_PendingCursor = batchEnd;
        m_FieldLineTraced += static_cast<int>(batch);
        const float measured = MillisecondsSince(start) / static_cast<float>(batch);
        m_TraceBatchMsPerLine = m_TraceBatchMsPerLine > 0.0f
                                        ? m_TraceBatchMsPerLine * 0.7f + measured * 0.3f
                                        : measured;
        for (char flag : produced) {
            if (flag) {
                geometryChanged = true;
            }
        }
    } else {
        while (m_PendingCursor < m_PendingFieldLines.size()) {
            TracedFieldLine *line = m_PendingFieldLines[m_PendingCursor++];
            if (!line) {
                continue;
            }
            if (!core::TraceFieldLine(line->seed, &FlexGravityMod::EvaluateFieldThunk, this, options,
                                      line->points)) {
                // Null field at the seed: nothing to draw, and it must not be
                // offered to the next re-anchor as a cache hit.
                line->empty = true;
            } else if (!line->points.empty()) {
                geometryChanged = true;
                SimplifyPolyline(line->points,
                                 core::kFieldLineStoredTolerance * m_DebugViewDistance,
                                 core::kFieldLineStoredPoints);
            }
            ++m_FieldLineTraced;
            if (MillisecondsSince(start) >= budgetSeconds * 1000.0f) {
                break;
            }
        }
    }
    if (geometryChanged) {
        ++m_FieldLineVersion;
    }

    m_FieldLinePending = static_cast<int>(m_PendingFieldLines.size() - m_PendingCursor);
    m_FieldLineLastTraceMs = static_cast<float>(MillisecondsSince(start));
    if (m_PendingCursor >= m_PendingFieldLines.size()) {
        m_PendingFieldLines.clear();
        m_PendingCursor = 0;
        m_FieldLinePending = 0;
    }
}

void FlexGravityMod::PruneFieldLines(const VxVector &camera) {
    FlexGravityMod::PhaseScope pruneScope(*this, PerfPruneFieldLines);
    m_FieldLinePruneCamera = camera;
    m_FieldLinePruneValid = true;
    // Two stages.  A seed farther than 2.5 view distances cannot have a single point
    // on screen (the trace is bounded to ~1.15 view distances around the camera at
    // trace time), so it is rejected without touching its points.  Everything nearer
    // is tested point by point: pruning on the seed alone threw away lines whose seed
    // had been left behind while the line itself still crossed the view sphere, and it
    // also dropped lines that had not been traced yet (their point list is empty), so
    // the coverage never followed the ball -- it only rebuilt once the whole area had
    // been left behind.
    const float visibleRadius = m_DebugViewDistance * 1.05f;
    const float visibleSquared = visibleRadius * visibleRadius;
    const float farRadius = m_DebugViewDistance * 2.5f;
    const float farSquared = farRadius * farRadius;

    size_t kept = 0;
    for (size_t index = 0; index < m_FieldLines.size(); ++index) {
        TracedFieldLine *line = m_FieldLines[index].get();
        bool keep = false;
        if (LengthSquared(Subtract(line->seed, camera)) <= farSquared) {
            for (const VxVector &point : line->points) {
                if (LengthSquared(Subtract(point, camera)) <= visibleSquared) {
                    keep = true;
                    break;
                }
            }
            // Never drop a line that is still waiting to be traced.
            if (!keep && !line->empty && line->points.empty()) {
                keep = true;
            }
        }
        if (keep) {
            m_FieldLines[kept++] = std::move(m_FieldLines[index]);
        } else {
            ++m_FieldLineDropped;
        }
    }
    if (kept != m_FieldLines.size()) {
        ++m_FieldLineVersion;
    }
    m_FieldLines.resize(kept);

    // Dropping renumbers the vector, so the pending pointers have to be rebuilt
    // from the lines that still have no points.
    if (m_PendingCursor < m_PendingFieldLines.size()) {
        m_PendingFieldLines.clear();
        for (const auto &line : m_FieldLines) {
            if (line->points.empty() && !line->empty) {
                m_PendingFieldLines.push_back(line.get());
            }
        }
        m_PendingCursor = 0;
        m_FieldLinePending = static_cast<int>(m_PendingFieldLines.size());
    }

    if (m_FieldLines.capacity() > 8192) {
        m_FieldLines.shrink_to_fit();
    }
}

void FlexGravityMod::DrawFieldLines(ImDrawList *draw, CKRenderContext *renderContext,
                                    CK3dEntity *ball) {
    m_FieldLineDrawn = 0;
    m_FieldLineVertices = 0;
    m_FieldLinePoints = 0;
    m_FieldLineProjected = 0;

    if (!draw || !ball || !renderContext || m_FieldLines.empty()) {
        return;
    }

    // The engine 3D path owns the field lines whenever it is active; it is drawn
    // from OnRender (post-render), not from here, because OnProcess is outside the
    // frame.  This leaves the ImGui path as the fallback only.
    if (UseSceneDraw()) {
        return;
    }
    const ImGuiIO &io = ImGui::GetIO();
    if (!(io.DisplaySize.x > 0.0f) || !(io.DisplaySize.y > 0.0f)) {
        return;
    }
    const int contextWidth = renderContext->GetWidth();
    const int contextHeight = renderContext->GetHeight();
    if (contextWidth <= 0 || contextHeight <= 0) {
        return;
    }

    const VxVector camera = CameraPosition(renderContext);
    const VxVector ballCentre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    const VxMatrix view = CameraWorldMatrix(renderContext);

    // Reuse the projection of the previous frame while neither the traced
    // geometry nor the view changed.  Sampling and projecting are the expensive
    // part; emitting the draw commands is not.
    // The cache stores screen positions, and those only depend on the traced
    // geometry and the view: the ball is a projection reference, not an input.
    // Keeping it in the key threw the whole cache away every frame the ball
    // moved, which is every frame of actual play.
    const bool fresh = m_LineCacheValid && m_FieldLineVersion == m_LineCacheVersion &&
                       std::memcmp(&view, &m_LineCacheView, sizeof(VxMatrix)) == 0 &&
                       m_LineCacheDisplayWidth == io.DisplaySize.x &&
                       m_LineCacheDisplayHeight == io.DisplaySize.y &&
                       m_LineCacheContextWidth == contextWidth &&
                       m_LineCacheContextHeight == contextHeight;
    if (!fresh) {
        RebuildFieldLineDrawCache(renderContext, ball, camera);
        m_LineCacheView = view;
        m_LineCacheBall = ballCentre;
        m_LineCacheDisplayWidth = io.DisplaySize.x;
        m_LineCacheDisplayHeight = io.DisplaySize.y;
        m_LineCacheContextWidth = contextWidth;
        m_LineCacheContextHeight = contextHeight;
        m_LineCacheVersion = m_FieldLineVersion;
    }
    if (m_LineScreen.empty() || m_LineClip.size() != m_LineScreen.size()) {
        return;
    }

    const float scaleX = io.DisplaySize.x / static_cast<float>(contextWidth);
    const float scaleY = io.DisplaySize.y / static_cast<float>(contextHeight);
    const ImU32 color = IM_COL32(235, 70, 70, 255);
    const float stepSquared = core::kFieldLineScreenStep * core::kFieldLineScreenStep;
    const float margin = 8.0f;

    // Reused across runs and frames: AddPolyline only reads the array.
    static std::vector<ImVec2> path;

    int vertices = 0;
    // Direction chevrons: a fixed pixel size, one every kFieldLineArrowPixels of
    // screen arc, capped by their own vertex budget so they can never crowd out
    // the lines themselves.
    const ImU32 arrowColor = IM_COL32(235, 70, 70, 220);
    float arrowRun = 0.0f;
    int arrowVertices = 0;
    const auto flush = [&]() {
        if (path.size() >= 2) {
            draw->AddPolyline(path.data(), static_cast<int>(path.size()), color, 1.5f,
                              ImDrawFlags_None);
            vertices += core::kFieldLineVerticesPerPoint * static_cast<int>(path.size());
            ++m_FieldLineDrawn;
        }
        path.clear();
        arrowRun = 0.0f;
    };

    for (const LineRun &run : m_LineRuns) {
        if (vertices >= core::kFieldLineVertexBudget) {
            break;
        }
        path.clear();
        const int end = run.begin + run.count;
        for (int index = run.begin; index < end; ++index) {
            const size_t slot = static_cast<size_t>(index);
            // Points behind the eye are already cut in world space while the draw
            // cache is built, so the engine's clip flags are not consulted here:
            // their polarity is not reliable (see the equipotential path) and a
            // wrong reading drops a whole run.
            const ImVec2 current(m_LineScreen[slot].x * scaleX, m_LineScreen[slot].y * scaleY);
            if (!(current.x == current.x) || !(current.y == current.y)) {
                flush();
                continue;
            }
            if (current.x < -margin || current.y < -margin || current.x > io.DisplaySize.x + margin ||
                current.y > io.DisplaySize.y + margin) {
                flush();
                continue;
            }
            float dx = 0.0f;
            float dy = 0.0f;
            if (!path.empty()) {
                dx = current.x - path.back().x;
                dy = current.y - path.back().y;
                if (dx * dx + dy * dy < stepSquared) {
                    continue;
                }
            }
            path.push_back(current);
            ++m_FieldLinePoints;

            // One chevron per ~40 px of screen arc, pointing along the line.
            if (path.size() >= 2) {
                const float length = std::sqrt(dx * dx + dy * dy);
                arrowRun += length;
                if (arrowRun >= core::kFieldLineArrowPixels && length > 1.0f &&
                    arrowVertices < core::kFieldLineArrowVertexBudget) {
                    const float ux = dx / length;
                    const float uy = dy / length;
                    const float head = 7.0f;
                    const float spread = 0.55f;
                    const float cosSpread = std::cos(spread);
                    const float sinSpread = std::sin(spread);
                    draw->AddLine(current,
                                  ImVec2(current.x - head * (ux * cosSpread - uy * sinSpread),
                                         current.y - head * (ux * sinSpread + uy * cosSpread)),
                                  arrowColor, 1.2f);
                    draw->AddLine(current,
                                  ImVec2(current.x - head * (ux * cosSpread + uy * sinSpread),
                                         current.y - head * (uy * cosSpread - ux * sinSpread)),
                                  arrowColor, 1.2f);
                    arrowVertices += core::kFieldLineVerticesPerPoint;
                    arrowRun = 0.0f;
                }
            }
            if (static_cast<int>(path.size()) >= core::kFieldLinePathLimit) {
                flush();
                // Keep the join: this polyline continues from the same point.
                path.push_back(current);
            }
        }
        flush();
        m_FieldLineVertices = vertices;
    }
    m_FieldLineVertices = vertices;
}

// Engine 3D path.  One world-space line-list buffer is built from the traced
// lines (chord-simplified, eye-culled) and handed to the render context, which
// transforms, clips and rasterises it with real depth occlusion.  The buffer is
// rebuilt only when the traced geometry version changes or the camera moved far
// enough for the chord tolerance to matter.
// Chord-simplifies one traced line into the staging buffer: keeps only the points
// that deviate more than the tolerance from the segment being accumulated, and breaks
// the run whenever the line leaves the view sphere or goes behind the eye.
void FlexGravityMod::AppendSceneLineGeometry(const TracedFieldLine &line, const VxVector &camera,
                                             const VxVector &forward, bool haveForward,
                                             float radiusSquared, float tolerance) {
    const std::vector<VxVector> &points = line.points;
    if (points.size() < 2) {
        return;
    }
    const size_t limit = static_cast<size_t>(core::kSceneLineVertexLimit);
    if (m_SceneStageVertices.size() >= limit) {
        return;
    }
    const auto deviation = [](const VxVector &point, const VxVector &from, const VxVector &to) {
        const VxVector span = Subtract(to, from);
        const float lengthSquared = LengthSquared(span);
        if (!(lengthSquared > 1.0e-12f)) {
            return std::sqrt(LengthSquared(Subtract(point, from)));
        }
        float t = core::Dot(Subtract(point, from), span) / lengthSquared;
        t = (std::max)(0.0f, (std::min)(1.0f, t));
        return std::sqrt(LengthSquared(Subtract(point, Add(from, Scale(span, t)))));
    };

    unsigned int previous = 0;
    bool haveRun = false;
    bool haveKept = false;
    bool haveHeld = false;
    VxVector kept(0.0f, 0.0f, 0.0f);
    VxVector held(0.0f, 0.0f, 0.0f);
    const auto emit = [&](const VxVector &point) {
        if (m_SceneStageVertices.size() >= limit) {
            return false;
        }
        const unsigned int index = static_cast<unsigned int>(m_SceneStageVertices.size());
        m_SceneStageVertices.push_back(point);
        if (haveRun) {
            m_SceneStageIndices.push_back(previous);
            m_SceneStageIndices.push_back(index);
        } else {
            haveRun = true;
        }
        previous = index;
        return true;
    };

    for (const VxVector &point : points) {
        if (LengthSquared(Subtract(point, camera)) > radiusSquared ||
            (haveForward && core::Dot(Subtract(point, camera), forward) <= 0.0f)) {
            if (haveHeld) {
                emit(held);
                haveHeld = false;
            }
            haveRun = false;
            haveKept = false;
            continue;
        }
        if (!haveKept) {
            if (!emit(point)) {
                return;
            }
            kept = point;
            haveKept = true;
            continue;
        }
        if (!haveHeld) {
            held = point;
            haveHeld = true;
            continue;
        }
        if (deviation(held, kept, point) <= tolerance) {
            held = point;
            continue;
        }
        if (!emit(held)) {
            return;
        }
        kept = held;
        held = point;
    }
    if (haveHeld) {
        emit(held);
    }
}

bool FlexGravityMod::DrawFieldLines3D(CKRenderContext *renderContext, CK3dEntity *ball) {
    FlexGravityMod::PhaseScope scope(*this, PerfDrawFieldLines);
    if (!renderContext || !ball || m_FieldLines.empty()) {
        return false;
    }
    if (!m_SceneDraw) {
        m_SceneDraw = std::make_shared<SceneDraw>();
    }

    const VxVector camera = CameraPosition(renderContext);
    const VxVector ballCentre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    const int viewportHeight = renderContext->GetHeight();
    const float pixelScale =
            2.0f * 0.577350f / (viewportHeight > 0 ? static_cast<float>(viewportHeight) : 720.0f);
    const float radiusSquared = m_DebugViewDistance * m_DebugViewDistance;
    const VxVector forward = Subtract(ballCentre, camera);
    const bool haveForward = LengthSquared(forward) > 0.0f;

    // The chord tolerance belongs to the rebuild state: it has to stay constant while
    // a staged rebuild is in progress, or the same line would be simplified
    // differently on different frames.
    if (!(m_SceneLineDistance > 0.0f)) {
        m_SceneLineDistance = (m_DebugViewDistance > 0.0f ? m_DebugViewDistance : 1.0f) * 0.5f;
    }
    const float tolerance = core::kFieldLineChordPixels * pixelScale * m_SceneLineDistance;

    // Rebuild a batch of lines per frame instead of the whole buffer at once.  Rolling
    // through a complex level re-anchors every 0.6 spacings, and rebuilding ~190k
    // vertices inside that frame was an 8 ms hitch every quarter second.  The previous
    // buffer keeps being drawn until the new one is complete, so the staged fill is
    // invisible: the lines only change when the new buffer is swapped in.
    // No trace-based deferral here: tracing averages ~1.6 ms while the overlay catches
    // up, so a "do not rebuild on trace frames" rule starved the buffer forever and the
    // lines vanished (measured: vertices=33, staged=0, drops=4730).
    // While more than half of the lattice is still untraced (a re-seed after a spacing
    // change or a jump), keep showing the previous buffer instead of swapping in a
    // buffer that only holds the few lines traced so far.
    const bool reseeding = m_FieldLinePending > 0 && !m_FieldLines.empty() &&
                           m_FieldLinePending > static_cast<int>(m_FieldLines.size()) / 2;
    if (!m_SceneRebuildPending && m_SceneLineVersion != m_FieldLineVersion && !reseeding) {
        m_SceneRebuildPending = true;
        m_SceneRebuildVersion = m_FieldLineVersion;
        m_SceneRebuildCursor = 0;
        m_SceneStageVertices.clear();
        m_SceneStageIndices.clear();
        m_SceneStageVertices.reserve(m_FieldLines.size() * 6 + 64);
        m_SceneStageIndices.reserve(m_FieldLines.size() * 12 + 64);
    }

    if (m_SceneRebuildPending) {
        const auto rebuildStart = Clock::now();
        const size_t limit = static_cast<size_t>(core::kSceneLineVertexLimit);
        while (m_SceneRebuildCursor < m_FieldLines.size() &&
               m_SceneStageVertices.size() < limit &&
               MillisecondsSince(rebuildStart) < core::kSceneRebuildBudgetMs) {
            AppendSceneLineGeometry(*m_FieldLines[m_SceneRebuildCursor], camera, forward,
                                    haveForward, radiusSquared, tolerance);
            ++m_SceneRebuildCursor;
        }
        if (m_SceneRebuildCursor >= m_FieldLines.size() ||
            m_SceneStageVertices.size() >= limit) {
            const size_t stageLimit = static_cast<size_t>(core::kSceneLineVertexLimit);
            // Direction chevrons, appended to the same buffer as extra line segments.
            // Each V lies in the plane facing the camera, so it reads as an arrow from
            // any angle instead of turning edge-on.
            const VxVector view = Subtract(ballCentre, camera);
            VxVector viewAxis(0.0f, 0.0f, 1.0f);
            if (LengthSquared(view) > 1.0e-6f) {
                Normalize(view, viewAxis);
            }
            int chevrons = 0;
            float arc = 0.0f;
            for (size_t index = 0; index + 1 < m_SceneStageIndices.size() && chevrons < 4000;
                 index += 2) {
                const unsigned int from = m_SceneStageIndices[index];
                const unsigned int to = m_SceneStageIndices[index + 1];
                const VxVector a = m_SceneStageVertices[from];
                const VxVector b = m_SceneStageVertices[to];
                const VxVector span = Subtract(b, a);
                const float length = std::sqrt(LengthSquared(span));
                if (!(length > 1.0e-5f)) {
                    continue;
                }
                arc += length;
                if (arc < core::kFieldLineArrowSpacing) {
                    continue;
                }
                arc = 0.0f;
                const VxVector direction = Scale(span, 1.0f / length);
                VxVector side = core::Cross(direction, viewAxis);
                if (!core::Normalize(side, side)) {
                    continue;
                }
                const float distance = std::sqrt(LengthSquared(Subtract(b, camera)));
                const float head = 6.0f * pixelScale * (distance > 1.0f ? distance : 1.0f);
                const VxVector back = Subtract(b, Scale(direction, head));
                const VxVector left = Add(back, Scale(side, head * 0.6f));
                const VxVector right = Subtract(back, Scale(side, head * 0.6f));
                const auto pushSegment = [&](const VxVector &p, const VxVector &q) {
                    if (m_SceneStageVertices.size() + 2 > stageLimit) {
                        return false;
                    }
                    const unsigned int first =
                            static_cast<unsigned int>(m_SceneStageVertices.size());
                    m_SceneStageVertices.push_back(p);
                    m_SceneStageVertices.push_back(q);
                    m_SceneStageIndices.push_back(first);
                    m_SceneStageIndices.push_back(first + 1);
                    return true;
                };
                if (!pushSegment(b, left) || !pushSegment(b, right)) {
                    break;
                }
                ++chevrons;
            }

            m_SceneLineVertices.swap(m_SceneStageVertices);
            m_SceneLineIndices.swap(m_SceneStageIndices);
            m_SceneStageVertices.clear();
            m_SceneStageIndices.clear();
            m_SceneLineVersion = m_SceneRebuildVersion;
            m_SceneLineCamera = camera;
            m_SceneRebuildPending = false;
            m_SceneRebuildMs = MillisecondsSince(rebuildStart);
        }
    }


    if (m_SceneLineVertices.size() < 2 || m_SceneLineIndices.empty()) {
        // Nothing to draw is not a failure: the fallback must not kick in and
        // re-draw an empty overlay through ImGui.
        return true;
    }

    const auto start = Clock::now();
    if (!m_SceneDraw->Begin(renderContext)) {
        return false;
    }
    bool drew = false;
    CKRenderManager *manager =
            (m_BML && m_BML->GetCKContext()) ? m_BML->GetCKContext()->GetRenderManager() : nullptr;
    // Both the tracing and the chord simplification are versioned: the device buffer
    // is only touched when the world-space geometry actually changed.
    if (m_SceneLineMeshVersion != m_SceneLineVersion || m_SceneLineMesh.Empty()) {
        m_SceneLineMeshVersion = -1;
        if (manager && m_SceneLineMesh.Upload(manager, renderContext, m_SceneLineVertices.data(),
                                             static_cast<int>(m_SceneLineVertices.size()),
                                             m_SceneLineIndices.data(),
                                             static_cast<int>(m_SceneLineIndices.size()),
                                             0xFFEB4646u, VX_LINELIST)) {
            m_SceneLineMeshVersion = m_SceneLineVersion;
        }
    }
    if (m_SceneLineMeshVersion == m_SceneLineVersion && !m_SceneLineMesh.Empty()) {
        drew = m_SceneLineMesh.Draw(renderContext);
        if (!drew) {
            // Device buffer refused: drop it and keep the lines visible through the
            // scratch path instead of losing the whole 3D pass for the session.
            m_SceneLineMesh.Release(manager);
            m_SceneLineMeshVersion = -1;
        }
    }
    if (!drew) {
        // Fallback: the per-frame scratch-buffer path, if no device buffer exists.
        drew = m_SceneDraw->Lines(m_SceneLineVertices.data(), nullptr,
                                  static_cast<int>(m_SceneLineVertices.size()),
                                  m_SceneLineIndices.data(),
                                  static_cast<int>(m_SceneLineIndices.size()), 0xFFEB4646u);
    }
    m_SceneDraw->End();
    m_SceneDrawMs = MillisecondsSince(start);
    m_SceneDrawVertices = m_SceneLineMesh.Empty() ? m_SceneDraw->VertexCount()
                                                  : m_SceneLineMesh.VertexCount();
    // Keep the diagnostics meaningful on the 3D path too (they used to be written
    // only by the ImGui path, which made both paths look empty).
    m_FieldLinePoints = static_cast<int>(m_SceneLineVertices.size());
    m_FieldLineDrawn = static_cast<int>(m_SceneLineMesh.DrawCalls());
    return drew;
}