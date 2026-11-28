#include "mod/FlexGravityMod.h"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include "core/Constants.h"
#include "core/MarchingTetrahedra.h"
#include "viz/SceneDraw.h"

// Equipotential overlay: surfaces of constant potential, extracted from a
// regular lattice that spans the view sphere.
//
// The potential is static, so the lattice only depends on where the camera is:
// it is snapped to its own world grid, which means rolling around inside one
// cell reuses every sample.  Crossing a cell boundary only samples the slab that
// is actually new (the shifted lattice keeps the rest), and the fill is spread
// over frames with a small budget; extraction and drawing then only run for what
// the band of levels around the ball actually covers.
//
// Only levels close to the ball's own potential are drawn.  A potential that
// grows with height has one surface every metre, and a camera sitting inside two
// hundred of them sees a single flat wash of colour; the band keeps the spacing
// the author asked for and bounds both the overdraw and the vertex count.

namespace {

using Clock = std::chrono::steady_clock;

// Iso values form a fixed global grid, k * levelStep.  At the reference gravity
// (20 m/s^2) and density 100 two neighbouring surfaces are one metre apart,
// which is exactly the spacing rule the field lines use; because the grid is
// absolute, surfaces do not move when the ball travels.
float LevelStepFor(float density) {
    const float safe = density > 1.0e-3f ? density : 1.0e-3f;
    return fg::core::kFieldLineReferenceGravity * (fg::core::kFieldLineDensityScale / safe);
}

// Half-transparent yellow: the surfaces are context, not the thing being read.
// The alpha is per sheet; the band above keeps at most seven of them stacked.
constexpr ImU32 kSurfaceColor = IM_COL32(250, 210, 90, fg::core::kEquipotentialSurfaceAlpha);

// Marching tetrahedra emits a triangle soup: every triangle carries its own
// copies of the shared vertices, and the silhouette is a chain of flat 6 m
// patches.  Welding the soup by position and averaging each welded vertex with
// its neighbours rounds that silhouette without touching the topology (the
// level a triangle belongs to is untouched, only positions move).
struct WeldEntry {
    int x = 0;
    int y = 0;
    int z = 0;
    VxVector position = VxVector(0.0f, 0.0f, 0.0f);
    VxVector sum = VxVector(0.0f, 0.0f, 0.0f);
    int neighbours = 0;
};

size_t WeldHash(int x, int y, int z) {
    return static_cast<size_t>(x) * 73856093u ^ static_cast<size_t>(y) * 19349663u ^
           static_cast<size_t>(z) * 83492791u;
}

void SmoothTriangleSoup(std::vector<VxVector> &triangles, float blend) {
    if (!(blend > 0.0f) || triangles.size() < 6) {
        return;
    }
    // 1/64 m welding tolerance: marching tetrahedra shares exact positions, so a
    // coarse grid is enough and collisions are verified by the stored key.
    const float scale = 64.0f;
    std::vector<WeldEntry> entries;
    entries.reserve(triangles.size());
    std::unordered_map<size_t, std::vector<size_t>> table;
    table.reserve(triangles.size() * 2);
    std::vector<size_t> welded(triangles.size(), 0);

    for (size_t index = 0; index < triangles.size(); ++index) {
        const VxVector &point = triangles[index];
        const int x = static_cast<int>(std::floor(point.x * scale));
        const int y = static_cast<int>(std::floor(point.y * scale));
        const int z = static_cast<int>(std::floor(point.z * scale));
        const size_t hash = WeldHash(x, y, z);
        size_t found = entries.size();
        for (size_t candidate : table[hash]) {
            if (entries[candidate].x == x && entries[candidate].y == y && entries[candidate].z == z) {
                found = candidate;
                break;
            }
        }
        if (found == entries.size()) {
            WeldEntry entry;
            entry.x = x;
            entry.y = y;
            entry.z = z;
            entry.position = point;
            table[hash].push_back(entries.size());
            entries.push_back(entry);
            found = entries.size() - 1;
        }
        welded[index] = found;
    }

    for (size_t triangle = 0; triangle + 2 < triangles.size(); triangle += 3) {
        for (int edge = 0; edge < 3; ++edge) {
            WeldEntry &a = entries[welded[triangle + edge]];
            WeldEntry &b = entries[welded[triangle + (edge + 1) % 3]];
            a.sum = Add(a.sum, b.position);
            ++a.neighbours;
            b.sum = Add(b.sum, a.position);
            ++b.neighbours;
        }
    }

    for (size_t index = 0; index < triangles.size(); ++index) {
        const WeldEntry &entry = entries[welded[index]];
        if (entry.neighbours == 0) {
            continue;
        }
        const float inverse = 1.0f / static_cast<float>(entry.neighbours);
        const VxVector average(entry.sum.x * inverse, entry.sum.y * inverse, entry.sum.z * inverse);
        triangles[index] = Add(entry.position, Scale(Subtract(average, entry.position), blend));
    }
}

} // namespace

void FlexGravityMod::DropEquipotentials() {
    m_Equipotentials = EquipotentialCache();
    m_EquipotentialSamples = 0;
    m_EquipotentialTriangles = 0;
    m_EquipotentialLevels = 0;
    m_EqDraw.clear();
    m_EqLocal.clear();
    m_EqScreen.clear();
    m_EqClip.clear();
    m_EqProjected = 0;
    m_EqCacheValid = false;
    m_EqSortValid = false;
    ++m_EqVersion;
}

void FlexGravityMod::UpdateEquipotentials(CK3dEntity *ball) {
    if (!m_EnableEquipotentials || m_TearingDown || !m_BML || !ball) {
        DropEquipotentials();
        return;
    }
    CKRenderContext *renderContext = m_BML->GetRenderContext();
    if (!renderContext) {
        return;
    }

    const VxVector camera = CameraPosition(renderContext);
    const float extent = m_DebugViewDistance > 1.0f ? m_DebugViewDistance : 1.0f;
    const int cells = core::kEquipotentialCells;
    const float cellSize = 2.0f * extent / static_cast<float>(cells);

    // Snap the lattice corner to the world grid: as long as the camera stays
    // within the same cell the lattice (and every sample) is unchanged.
    const VxVector origin(std::floor((camera.x - extent) / cellSize) * cellSize,
                          std::floor((camera.y - extent) / cellSize) * cellSize,
                          std::floor((camera.z - extent) / cellSize) * cellSize);

    EquipotentialCache &cache = m_Equipotentials;
    const int points = cells + 1;
    const size_t total = static_cast<size_t>(points) * points * points;

    const auto resetLattice = [&](const VxVector &newOrigin) {
        cache.origin = newOrigin;
        cache.cellSize = cellSize;
        cache.cells = cells;
        cache.values.assign(total, 0.0f);
        cache.validSample.assign(total, 0);
        cache.filled = 0;
        cache.cursor = 0;
        cache.extracted = false;
        cache.bandFirst = 0;
        cache.bandLast = -1;
        cache.triangles.clear();
        cache.depths.clear();
        cache.order.clear();
        cache.levels = 0;
    };

    if (cache.values.size() != total || cache.cells != cells || cache.cellSize != cellSize ||
        cache.validSample.size() != total) {
        resetLattice(origin);
    } else {
        // The snapped origin only ever moves in whole cells, so the previous
        // samples can be reused: shift them in place (through a scratch copy)
        // and let the fill evaluate just the new slab.
        //
        // `shift` is how many cells the old origin sits above the new one, so
        // the sample that now lives at index p is the one that used to live at
        // p - shift (both are the same world position).
        const int shiftX = static_cast<int>(std::lround((cache.origin.x - origin.x) / cellSize));
        const int shiftY = static_cast<int>(std::lround((cache.origin.y - origin.y) / cellSize));
        const int shiftZ = static_cast<int>(std::lround((cache.origin.z - origin.z) / cellSize));
        if (std::abs(shiftX) > 1 || std::abs(shiftY) > 1 || std::abs(shiftZ) > 1) {
            resetLattice(origin);
        } else if (shiftX != 0 || shiftY != 0 || shiftZ != 0) {
            std::vector<float> shifted(total, 0.0f);
            std::vector<char> shiftedValid(total, 0);
            size_t valid = 0;
            for (int z = 0; z < points; ++z) {
                const int sourceZ = z - shiftZ;
                for (int y = 0; y < points; ++y) {
                    const int sourceY = y - shiftY;
                    for (int x = 0; x < points; ++x) {
                        const int sourceX = x - shiftX;
                        const size_t destination =
                                static_cast<size_t>(x) + static_cast<size_t>(points) *
                                        (static_cast<size_t>(y) + static_cast<size_t>(points) * z);
                        if (sourceX < 0 || sourceX >= points || sourceY < 0 || sourceY >= points ||
                            sourceZ < 0 || sourceZ >= points) {
                            continue;
                        }
                        const size_t source = static_cast<size_t>(sourceX) +
                                              static_cast<size_t>(points) *
                                                      (static_cast<size_t>(sourceY) +
                                                       static_cast<size_t>(points) * sourceZ);
                        shifted[destination] = cache.values[source];
                        shiftedValid[destination] = cache.validSample[source];
                        valid += shiftedValid[destination] ? 1 : 0;
                    }
                }
            }
            cache.values.swap(shifted);
            cache.validSample.swap(shiftedValid);
            cache.origin = origin;
            cache.filled = valid;
            cache.cursor = 0;
            // The samples are still there, but they describe a different
            // lattice: the triangles have to be rebuilt (cheap, and it happens
            // in this same call because every sample is already valid).
            cache.extracted = false;
        }
    }

    if (cache.filled < total) {
        FlexGravityMod::PhaseScope sampleScope(*this, PerfSampleEquipotentials);
        // Sampling the lattice is pure math over read-only level data and every index owns
        // its own slot, so it splits cleanly over worker threads.  Strided partitioning
        // (index % workers) keeps the load even even when the lattice was partially filled
        // by the sliding window.  cache.cursor is only bookkeeping from here on.
        const unsigned int hardware = std::thread::hardware_concurrency();
        const int workers = static_cast<int>((std::min)(8u, (std::max)(1u, hardware)));
        const auto fillRange = [&](int worker) {
            const auto start = Clock::now();
            size_t sampled = 0;
            for (size_t index = static_cast<size_t>(worker); index < total;
                 index += static_cast<size_t>(workers)) {
                if (cache.validSample[index]) {
                    continue;
                }
                const int x = static_cast<int>(index % static_cast<size_t>(points));
                const int y = static_cast<int>((index / static_cast<size_t>(points)) %
                                               static_cast<size_t>(points));
                const int z = static_cast<int>(index / (static_cast<size_t>(points) * points));
                cache.values[index] = PotentialAtPoint(
                        VxVector(origin.x + static_cast<float>(x) * cellSize,
                                 origin.y + static_cast<float>(y) * cellSize,
                                 origin.z + static_cast<float>(z) * cellSize));
                cache.validSample[index] = 1;
                ++sampled;
                if ((sampled & 0x3F) == 0) {
                    const float elapsed =
                            std::chrono::duration<float>(Clock::now() - start).count();
                    if (elapsed >= core::kEquipotentialSampleBudgetSeconds) {
                        break;
                    }
                }
            }
            return sampled;
        };
        std::vector<std::thread> threads;
        std::vector<size_t> produced(static_cast<size_t>(workers), 0);
        if (workers > 1 && total >= 512) {
            threads.reserve(static_cast<size_t>(workers));
            for (int worker = 1; worker < workers; ++worker) {
                threads.emplace_back([&, worker]() {
                    produced[static_cast<size_t>(worker)] = fillRange(worker);
                });
            }
            produced[0] = fillRange(0);
            for (std::thread &thread : threads) {
                thread.join();
            }
        } else {
            produced[0] = fillRange(0);
        }
        for (size_t count : produced) {
            cache.filled += count;
        }
        cache.cursor = static_cast<size_t>(cache.filled) >= total ? total : 0;
        m_EquipotentialSamples = static_cast<int>(cache.filled);
    }

    // Band of levels around the ball, in whole level steps so that walking does
    // not change which surfaces exist until a step boundary is crossed.
    const float step = LevelStepFor(m_EquipotentialDensity);
    const VxVector ballCentre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    const float ballPotential = PotentialAtPoint(ballCentre);
    int ballLevel = step > 0.0f ? static_cast<int>(std::floor(ballPotential / step)) : 0;
    if (step > 0.0f && cache.extracted && cache.levelStep == step) {
        // Hysteresis: the ball's potential oscillates around a level boundary while it
        // rolls, and a plain floor() re-extracted 36000 triangles ten times a second
        // (band 2..8 -> 3..9 -> 4..10 in the log).  Stay on the current level until the
        // ball is a margin past its centre.
        const float continuous = ballPotential / step;
        const float delta = continuous - (static_cast<float>(cache.ballLevel) + 0.5f);
        if (std::fabs(delta) <= 0.5f + core::kEquipotentialBandHysteresis) {
            ballLevel = cache.ballLevel;
        }
    }
    const int bandFirst = ballLevel - core::kEquipotentialBandHalf;
    const int bandLast = ballLevel + core::kEquipotentialBandHalf;

    if (m_EquipotentialRebuildCooldown > 0) {
        --m_EquipotentialRebuildCooldown;
    }
    // The extraction is CPU work on the render thread (marching + smoothing + sort) and a
    // dense band can cost several milliseconds.  When the last one was expensive, wait a
    // few frames before the next one instead of rebuilding on every crossing.
    if (cache.filled >= total && m_EquipotentialRebuildCooldown == 0 &&
        (!cache.extracted || cache.bandFirst != bandFirst || cache.bandLast != bandLast ||
         cache.levelStep != step)) {
        cache.bandFirst = bandFirst;
        cache.bandLast = bandLast;
        cache.ballLevel = ballLevel;
        ExtractEquipotentials();
        const float buildMs = m_Equipotentials.lastBuildMs;
        m_EquipotentialRebuildCooldown =
                buildMs > core::kEquipotentialRebuildBudgetMs
                        ? (std::min)(30, static_cast<int>(buildMs / core::kEquipotentialRebuildBudgetMs))
                        : 0;
    }
}

void FlexGravityMod::ExtractEquipotentials() {
    FlexGravityMod::PhaseScope extractScope(*this, PerfExtractEquipotentials);
    ++m_PerfExtractionCount;
    EquipotentialCache &cache = m_Equipotentials;
    const auto start = Clock::now();
    const int points = cache.cells + 1;
    if (points < 2 || cache.values.size() != static_cast<size_t>(points) * points * points) {
        return;
    }

    cache.triangles.clear();
    cache.depths.clear();
    cache.order.clear();
    cache.levels = 0;

    float lowest = cache.values[0];
    float highest = cache.values[0];
    for (float value : cache.values) {
        lowest = (std::min)(lowest, value);
        highest = (std::max)(highest, value);
    }

    const float step = LevelStepFor(m_EquipotentialDensity);
    if (!(step > 0.0f) || !(highest > lowest)) {
        cache.extracted = true;
        cache.levelStep = step;
        m_EqCacheValid = false;
        ++m_EqVersion;
        return;
    }
    cache.levelStep = step;

    // Only the band around the ball, clamped to the levels the lattice actually
    // contains.  The absolute grid is kept, so the spacing between two surfaces
    // is exactly what the density says.
    const int lowestLevel = static_cast<int>(std::ceil(lowest / step));
    const int highestLevel = static_cast<int>(std::floor(highest / step));
    int first = (std::max)(cache.bandFirst, lowestLevel);
    int last = (std::min)(cache.bandLast, highestLevel);
    if (last - first + 1 > core::kEquipotentialMaxLevels) {
        last = first + core::kEquipotentialMaxLevels - 1;
    }

    std::vector<float> levels;
    for (int level = first; level <= last; ++level) {
        const float iso = static_cast<float>(level) * step;
        if (!(iso > lowest) || !(iso < highest)) {
            continue;
        }
        levels.push_back(iso);
    }

    // Always record how many levels the band actually produced: a stale count
    // hides the case where the ball's band no longer intersects the lattice.
    cache.levels = static_cast<int>(levels.size());
    if (!levels.empty()) {
        core::ExtractIsosurfaces(cache.values.data(), points, points, points, cache.origin,
                                 cache.cellSize, levels.data(), static_cast<int>(levels.size()),
                                 cache.triangles);
    }
    // Defensive cap: the band is bounded, but a tiny cell size could still ask
    // for more triangles than the draw list should ever see.
    if (cache.triangles.size() / 3 > static_cast<size_t>(core::kEquipotentialMaxTriangles)) {
        cache.triangles.resize(static_cast<size_t>(core::kEquipotentialMaxTriangles) * 3);
    }
    SmoothTriangleSoup(cache.triangles, core::kEquipotentialSmoothBlend);

    const VxVector camera = CameraPosition(m_BML ? m_BML->GetRenderContext() : nullptr);
    SortEquipotentialTriangles(camera);

    cache.extracted = true;
    // One line per extraction: the band, the lattice range it was clamped to and
    // the triangle count together say whether "the surfaces did not appear" is
    // "the band misses the lattice" (0 triangles) or a drawing problem.
    LogInfo("equipotentials: cells=%d band=%d..%d levels=%zu triangles=%zu (lattice %.2f..%.2f)",
            cache.cells, cache.bandFirst, cache.bandLast, levels.size(), cache.triangles.size(),
            lowest, highest);
    m_EquipotentialTriangles = static_cast<int>(cache.triangles.size() / 3);
    m_EquipotentialLevels = cache.levels;
    cache.lastBuildMs = std::chrono::duration<float>(Clock::now() - start).count() * 1000.0f;
    m_EqCacheValid = false;
    ++m_EqVersion;
}

// Painter's algorithm: translucent surfaces have no depth test in a 2D draw
// list, so they are blended from the farthest triangle to the nearest.
void FlexGravityMod::SortEquipotentialTriangles(const VxVector &camera) {
    EquipotentialCache &cache = m_Equipotentials;
    const size_t triangleCount = cache.triangles.size() / 3;
    cache.depths.resize(triangleCount);
    cache.order.resize(triangleCount);
    for (size_t index = 0; index < triangleCount; ++index) {
        const VxVector &a = cache.triangles[index * 3];
        const VxVector &b = cache.triangles[index * 3 + 1];
        const VxVector &c = cache.triangles[index * 3 + 2];
        const VxVector centre((a.x + b.x + c.x) / 3.0f, (a.y + b.y + c.y) / 3.0f,
                              (a.z + b.z + c.z) / 3.0f);
        cache.depths[index] = LengthSquared(Subtract(centre, camera));
        cache.order[index] = static_cast<unsigned int>(index);
    }
    std::sort(cache.order.begin(), cache.order.end(),
              [&cache](unsigned int left, unsigned int right) {
                  return cache.depths[left] > cache.depths[right];
              });
    m_EqSortCamera = camera;
    m_EqSortValid = true;
}

// Selects the triangles to draw (the nearest ones, then reversed into painter
// order), flattens them into the ball's space and projects the whole array in
// one engine call.
void FlexGravityMod::RebuildEquipotentialDrawCache(CKRenderContext *renderContext,
                                                    CK3dEntity *ball, const VxVector &camera,
                                                    const VxVector &forward) {
    FlexGravityMod::PhaseScope rebuildScope(*this, PerfRebuildEquipotentials);
    ++m_PerfRebuildEquipotentialCount;
    m_EqDraw.clear();
    m_EqLocal.clear();
    m_EqScreen.clear();
    m_EqClip.clear();
    m_EqProjected = 0;
    m_EqCacheValid = false;

    const EquipotentialCache &cache = m_Equipotentials;
    if (cache.triangles.empty()) {
        return;
    }

    // Cull the triangles that sit entirely behind the eye here, in world space,
    // where the answer is exact.  The engine's per-vertex clip flags were used for
    // this and are not usable: whatever their polarity, the old test rejected 98%
    // of every selected triangle (measured: selected=58.4M drawn=0.64M over one
    // session), which is why the surfaces only ever appeared as a few fragments.
    const size_t limit = static_cast<size_t>(core::kEquipotentialTriangleBudget);
    for (size_t index = cache.order.size(); index-- > 0 && m_EqDraw.size() < limit;) {
        const unsigned int triangle = cache.order[index];
        const size_t base = static_cast<size_t>(triangle) * 3;
        if (core::Dot(Subtract(cache.triangles[base], camera), forward) <= 0.0f &&
            core::Dot(Subtract(cache.triangles[base + 1], camera), forward) <= 0.0f &&
            core::Dot(Subtract(cache.triangles[base + 2], camera), forward) <= 0.0f) {
            continue;
        }
        m_EqDraw.push_back(triangle);
    }
    std::reverse(m_EqDraw.begin(), m_EqDraw.end());

    const VxMatrix inverseBall = ball->GetInverseWorldMatrix();
    m_EqLocal.resize(m_EqDraw.size() * 3);
    for (size_t index = 0; index < m_EqDraw.size(); ++index) {
        const size_t base = static_cast<size_t>(m_EqDraw[index]) * 3;
        for (size_t corner = 0; corner < 3; ++corner) {
            m_EqLocal[index * 3 + corner] = inverseBall * cache.triangles[base + corner];
        }
    }

    ProjectBatch(renderContext, ball, m_EqLocal.data(), m_EqLocal.size(), m_EqScreen, m_EqClip);
    if (m_EqScreen.size() != m_EqLocal.size() || m_EqClip.size() != m_EqLocal.size()) {
        m_EqDraw.clear();
        m_EqLocal.clear();
        m_EqScreen.clear();
        m_EqClip.clear();
        return;
    }
    m_EqProjected = static_cast<int>(m_EqScreen.size());
    m_EqCacheValid = true;
}

void FlexGravityMod::DrawEquipotentials(ImDrawList *draw, CKRenderContext *renderContext,
                                        CK3dEntity *ball) {
    m_EquipotentialTriangles = 0;
    const EquipotentialCache &cache = m_Equipotentials;
    // The triangles of the previous lattice are kept while a new one is being
    // filled, so crossing a cell boundary does not blank the overlay for a frame.
    if (!draw || !renderContext || !ball || cache.triangles.empty()) {
        ++m_EqDiagEmptyFrames;
        return;
    }

    // The engine 3D path owns the surfaces whenever it is active; it is drawn from
    // OnRender, not from here.  This is the fallback only.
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

    // As with the field lines, the projected cache only depends on the geometry
    // and the view: the ball is the projection reference, not an input.
    const bool fresh = m_EqCacheValid && m_EqVersion == m_EqCacheVersion &&
                       std::memcmp(&view, &m_EqCacheView, sizeof(VxMatrix)) == 0 &&
                       m_EqCacheDisplayWidth == io.DisplaySize.x &&
                       m_EqCacheDisplayHeight == io.DisplaySize.y &&
                       m_EqCacheContextWidth == contextWidth &&
                       m_EqCacheContextHeight == contextHeight;
    if (!fresh) {
        // The blend order only has to follow a camera that actually moved, and
        // re-sorting thousands of triangles every frame is not free.
        if (!m_EqSortValid ||
            LengthSquared(Subtract(camera, m_EqSortCamera)) >
                    core::kEquipotentialResortDistance * core::kEquipotentialResortDistance) {
            SortEquipotentialTriangles(camera);
        }
        RebuildEquipotentialDrawCache(renderContext, ball, camera, Subtract(ballCentre, camera));
        m_EqCacheView = view;
        m_EqCacheBall = ballCentre;
        m_EqCacheDisplayWidth = io.DisplaySize.x;
        m_EqCacheDisplayHeight = io.DisplaySize.y;
        m_EqCacheContextWidth = contextWidth;
        m_EqCacheContextHeight = contextHeight;
        m_EqCacheVersion = m_EqVersion;
    }
    if (m_EqScreen.empty() || m_EqClip.size() != m_EqScreen.size()) {
        ++m_EqDiagEmptyFrames;
        return;
    }

    const float scaleX = io.DisplaySize.x / static_cast<float>(contextWidth);
    const float scaleY = io.DisplaySize.y / static_cast<float>(contextHeight);
    const float margin = 32.0f;

    // A 12/255 fill needs no anti-aliased fringe: the fringe would be invisible
    // and it costs twice the vertices and seven times the indices.
    const ImDrawListFlags savedFlags = draw->Flags;
    draw->Flags &= ~ImDrawListFlags_AntiAliasedFill;

    int drawn = 0;
    int vertices = 0;
    for (size_t index = 0; index < m_EqDraw.size(); ++index) {
        const size_t base = index * 3;
        // All three corners outside the same frustum plane: the triangle cannot
        // appear on screen.
        // No clip-flag test here: see RebuildEquipotentialDrawCache.  The margin
        // test below plus the world-space eye culling already cover that case.
        const ImVec2 a(m_EqScreen[base].x * scaleX, m_EqScreen[base].y * scaleY);
        const ImVec2 b(m_EqScreen[base + 1].x * scaleX, m_EqScreen[base + 1].y * scaleY);
        const ImVec2 c(m_EqScreen[base + 2].x * scaleX, m_EqScreen[base + 2].y * scaleY);

        // Whole triangle off-screen: skip it before touching the draw list.
        if ((a.x < -margin && b.x < -margin && c.x < -margin) ||
            (a.x > io.DisplaySize.x + margin && b.x > io.DisplaySize.x + margin &&
             c.x > io.DisplaySize.x + margin) ||
            (a.y < -margin && b.y < -margin && c.y < -margin) ||
            (a.y > io.DisplaySize.y + margin && b.y > io.DisplaySize.y + margin &&
             c.y > io.DisplaySize.y + margin)) {
            ++m_EqDiagMarginReject;
            continue;
        }

        draw->AddTriangleFilled(a, b, c, kSurfaceColor);
        ++drawn;
        vertices += core::kEquipotentialVerticesPerTriangle;
        if (vertices >= core::kEquipotentialVertexBudget) {
            break;
        }
    }

    draw->Flags = savedFlags;
    m_EquipotentialTriangles = drawn;
    m_EqDiagSelected += static_cast<int>(m_EqDraw.size());
    m_EqDiagDrawn += drawn;
    if (drawn == 0) {
        ++m_EqDiagEmptyFrames;
    }
}

// Engine 3D path: the extracted triangle soup goes straight to the render
// context, depth tested against the scene and blended without depth writes.  The
// blend order is the extraction order rather than the per-camera painter sort the
// 2D path needs: with a real depth buffer the wrong sheet order is a subtle
// colour error instead of a hole.
bool FlexGravityMod::DrawEquipotentials3D(CKRenderContext *renderContext, CK3dEntity *ball) {
    FlexGravityMod::PhaseScope scope(*this, PerfDrawEquipotentials);
    const EquipotentialCache &cache = m_Equipotentials;
    if (!renderContext || !ball) {
        return false;
    }
    if (cache.triangles.size() < 3) {
        // No surface in the band right now: nothing to draw, not a failure.
        return true;
    }
    if (!m_SceneDraw) {
        m_SceneDraw = std::make_shared<SceneDraw>();
    }

    if (m_SceneSurfaceVersion != m_EqVersion ||
        m_SceneSurfaceVertices.size() != cache.triangles.size()) {
        m_SceneSurfaceVertices = cache.triangles;
        m_SceneSurfaceIndices.resize(cache.triangles.size());
        for (size_t index = 0; index < cache.triangles.size(); ++index) {
            m_SceneSurfaceIndices[index] = static_cast<unsigned int>(index);
        }
        m_SceneSurfaceVersion = m_EqVersion;
    }
    if (m_SceneSurfaceIndices.size() < 3) {
        // Nothing to draw is not a failure: reporting one here disabled the whole
        // 3D path (field lines included) with an empty error string.
        return true;
    }

    // 250,210,90 at the configured alpha, in the engine's 0xAARRGGBB layout.
    const CKDWORD color = (static_cast<CKDWORD>(core::kEquipotentialSurfaceAlpha) << 24) | 0x00FAD25Au;
    const auto start = Clock::now();
    if (!m_SceneDraw->Begin(renderContext)) {
        return false;
    }
    bool drew = false;
    CKRenderManager *manager =
            (m_BML && m_BML->GetCKContext()) ? m_BML->GetCKContext()->GetRenderManager() : nullptr;
    // The triangles only change when a new band is extracted: upload then, draw the
    // resident buffer every frame.
    if (m_SceneSurfaceMeshVersion != m_SceneSurfaceVersion || m_SceneSurfaceMesh.Empty()) {
        m_SceneSurfaceMeshVersion = -1;
        if (manager &&
            m_SceneSurfaceMesh.Upload(manager, renderContext, m_SceneSurfaceVertices.data(),
                                      static_cast<int>(m_SceneSurfaceVertices.size()),
                                      m_SceneSurfaceIndices.data(),
                                      static_cast<int>(m_SceneSurfaceIndices.size()), color,
                                      VX_TRIANGLELIST)) {
            m_SceneSurfaceMeshVersion = m_SceneSurfaceVersion;
        }
    }
    if (m_SceneSurfaceMeshVersion == m_SceneSurfaceVersion && !m_SceneSurfaceMesh.Empty()) {
        m_SceneDraw->BlendForSurfaces();
        drew = m_SceneSurfaceMesh.Draw(renderContext);
        if (!drew) {
            m_SceneSurfaceMesh.Release(manager);
            m_SceneSurfaceMeshVersion = -1;
        }
    }
    if (!drew) {
        drew = m_SceneDraw->Triangles(
                m_SceneSurfaceVertices.data(), static_cast<int>(m_SceneSurfaceVertices.size()),
                m_SceneSurfaceIndices.data(), static_cast<int>(m_SceneSurfaceIndices.size()), color);
    }
    m_SceneDraw->End();
    m_SceneDrawMs += std::chrono::duration<float>(Clock::now() - start).count() * 1000.0f;
    m_SceneDrawVertices += m_SceneSurfaceMesh.Empty()
                                   ? m_SceneDraw->VertexCount()
                                   : m_SceneSurfaceMesh.VertexCount();
    m_EquipotentialTriangles = static_cast<int>(m_SceneSurfaceIndices.size() / 3);
    return drew;
}
