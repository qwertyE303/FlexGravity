#pragma once

#include <VxVector.h>

namespace fg::core {

// IPion's fixed PSI step is 1/66 s.  SetPhysicsForce's raw value is the
// per-step impulse, so raw = mass * acceleration / 66.
inline constexpr float kForceScale = 66.0f;

// The physics simulation advances at this fixed rate, so evaluating the
// fields faster than this cannot change the result of a physics step.
inline constexpr float kPhysicsStepSeconds = 1.0f / 66.0f;

// Only guards divisions; it is not a clamp and not a gameplay parameter.
inline constexpr float kTinyDistance = 1.0e-6f;

inline constexpr int kMaxCurvePoints = 4096;

// A body is judged by one point: its origin, i.e. the translation of its world
// matrix.  That is also the point SetPhysicsForce pulls on, so "inside the
// region" and "receives the force" can never disagree.
inline constexpr int kBodySampleCount = 1;

// Squared acceleration below which a body is considered force-free.
inline constexpr float kNoAccelerationSquared = 1.0e-8f;

// A slanted ray avoids most axis-aligned edge hits on box-shaped regions.
inline constexpr float kRegionRayDirectionX = 0.37139067f;
inline constexpr float kRegionRayDirectionY = 0.61898445f;
inline constexpr float kRegionRayDirectionZ = 0.69179575f;

// Ballance's world is Y-up and the engine pulls every dynamic object with
// (0, -20, 0).  The Virtools 2.1 SDK shipped with the mod SDK does not expose
// CKPhysicsManager, so this constant is the only way to know it.  Fields are
// additive on top of it, which is also what the debug overlay displays.
inline const VxVector kVanillaGravity(0.0f, -20.0f, 0.0f);

// Debug overlay: the gravity arrow keeps a fixed world-space length so its
// direction stays readable at any field magnitude.  This is a drawing constant,
// not a field parameter.  The length is measured from the ball centre, and the
// part inside the ball (radius 2 m) is not drawn.
inline constexpr float kGravityArrowLength = 7.0f;

// Arrow proportions, in world units (metres).  Every one of them is multiplied
// by the local pixels-per-metre factor when drawing, so the arrow shrinks with
// distance exactly like a solid object would.
inline constexpr float kGravityArrowShaftBase = 0.100f;   // shaft radius at the tail
inline constexpr float kGravityArrowShaftTip = 0.065f;    // shaft radius where the head starts
inline constexpr float kGravityArrowHeadLength = 0.850f;  // head length
inline constexpr float kGravityArrowHeadRadius = 0.300f;  // head half width

// Below this projected length the arrow is not drawn at all: the overlay only
// shows the magnitude at the ball, exactly like a zero field.  At 8000 world
// units a 5 m arrow is about half a pixel, and a sub-pixel arrow is a smear
// with no readable direction anyway.
inline constexpr float kGravityArrowMinPixels = 1.0f;

// Wood and stone balls are 4 m across (radius 2) and that radius is baked into
// the level script; the engine reports it through OnPhysicalize.  This is only
// the fallback for a ball that was never physicalized.
inline constexpr float kDefaultBallRadius = 2.0f;

// --- Field line overlay -----------------------------------------------------
// Density is "lines per 100 world units at the vanilla gravity magnitude", the
// same scale the settings panel documents: spacing = (100 / density) *
// sqrt(20 / |g|).  At density 100 and |g| = 20 there is one line per metre.
inline constexpr float kFieldLineDensityScale = 100.0f;
inline constexpr float kFieldLineReferenceGravity = 20.0f;

// Traced with RK4 on the normalised field.  The step starts at kFieldLineStep
// and adapts to the curvature: it grows while the direction turns less than
// ~0.5 degrees per step (a uniform field becomes a handful of long segments)
// and halves again above ~5 degrees, so the drawn polyline keeps its accuracy
// without paying a fine step in flat regions.
inline constexpr float kFieldLineStep = 0.5f;
// The step may grow up to this arc length while the line stays straight.  8 m is
// cheap (a 200 m line is ~25 steps) and the polygonal look it used to cause is
// now handled where it belongs: curvature halves the step (5 degree turn limit)
// and the draw cache drops points that stay within 0.75 px of the chord.
// Was 8 m: a smooth run grew the step to 8 m, and the single 5-degree turn check then
// only halved it to 4 m on entering a point source, which is what read as a visible
// polyline near sources.  2 m keeps the facet length under the chord tolerance.
inline constexpr float kFieldLineMaxStep = 2.0f;
inline constexpr float kFieldLineMinTurnCosine = 0.99996192f; // cos(0.5 deg)
inline constexpr float kFieldLineMaxTurnCosine = 0.99965732f; // cos(1.5 deg)
// 120 steps at up to 8 m each is ~960 m of arc: more than enough to cross a view
// sphere of radius 115 m, and it removes the 3.2 km worst case that made a single
// line cost 1600 field evaluations.
// Doubled when the step ceiling came down from 8 m to 2 m: the reach has to stay the
// same, otherwise the lines end before the edge of the debug view.
inline constexpr int kFieldLineMaxSteps = 240;
inline constexpr float kFieldLineMinMagnitude = 1.0e-4f;

// A traced line ends slightly outside the drawn sphere, so the visible part is
// never cut off by the tracer itself.
inline constexpr float kFieldLineTraceMargin = 1.15f;

// The seed lattice is re-anchored to the ball when it moved more than this
// fraction of the spacing, or when the local gravity direction turned more than
// about 5 degrees.  Between re-anchors the cached lines are reused as they are.
// A rebuild of the whole line cache is only worth it when the native spacing
// (which follows |g| at the ball) drifted this much, or when the user actually
// edited the density / view distance.  Without the dead band the cache was
// dropped on almost every frame while the ball rolled through a source field.
// Hysteresis band for the spacing drift: the cache is thrown away only when the
// native spacing left [0.5x, 2x] of what it was built with.
inline constexpr float kFieldLineSpacingDrift = 0.25f;
inline constexpr float kFieldLineSpacingDriftDown = 0.5f;
inline constexpr float kFieldLineSpacingDriftUp = 2.5f;
// |g| -> 0 near a field null would send the spacing to infinity; cap both ends so
// the lattice always stays well defined.
inline constexpr float kFieldLineMinSpacing = 0.05f;
inline constexpr float kFieldLineMaxSpacingFraction = 0.20f;
// Re-anchor only after half a cell of travel: the seed lattice is world anchored,
// so smaller moves cannot change which seeds exist, and re-anchoring at 0.3 was
// costing 2.6 ms on almost every frame while rolling.
// Re-anchor only every this many spacings of travel: the ring of newly visible
// seeds then appears a few metres late at the edge of the sphere, where it cannot
// be seen, while the seed bookkeeping runs a third as often.
// Re-anchor every 0.6 spacings of travel.  A larger factor let the ball outrun the
// seeded region before a new anchor was seeded, which showed up as "the lines stop
// following the ball".
inline constexpr float kFieldLineReanchorFraction = 0.60f;
inline constexpr float kFieldLineReanchorCosine = 0.996f;

// A cached line serves a seed if the two are closer than this fraction of the
// spacing.  That is what makes movement incremental instead of a full rebuild.
inline constexpr float kFieldLineMatchFraction = 0.50f;

// Lines that no longer reach the view sphere are dropped.
inline constexpr float kFieldLinePruneSeconds = 0.25f;

// Tracing happens on the render thread, so it is spread over frames: each frame
// traces at most this many milliseconds worth of new lines.  The first fill of a
// large view sphere therefore takes a few frames instead of one long stall.
inline constexpr float kFieldLineFrameBudgetSeconds = 0.004f;
// While more than a few dozen lines are waiting the overlay is still "filling in",
// and spending 8 ms beats leaving the screen empty for another second.
inline constexpr float kFieldLineFirstFillBudgetSeconds = 0.008f;
// Lines traced per frame when several worker threads share the work.
inline constexpr int kFieldLineParallelBatch = 96;

// Drawing: decimate by screen distance (dense near the camera, coarse far away)
// and stop once this many points are queued.  One point costs four ImGui
// vertices (an anti-aliased thick stroke writes four vertices per point), and
// the surfaces are drawn into the same list, so the two budgets together stay
// far below the 65535 vertices a 16-bit index buffer can address.
// Screen-space simplification tolerance, in pixels.  3 px was visible as a
// kink at any distance; 0.75 px is under one pixel of chord error.
inline constexpr float kFieldLineScreenStep = 0.75f;

// World-space chord tolerance for the draw-cache simplification, in pixels: a
// point is dropped when it deviates from the kept chord by less than this many
// pixels at its own distance from the camera.
inline constexpr float kFieldLineChordPixels = 0.75f;

// Ceiling for the engine line buffer: 250k world vertices is ~4 MB of position
// data, which the per-frame DrawPrimitive copy still handles comfortably.
// Vertex budget for the persistent line mesh.  Submitting this on DX8 measured
// 0.086 ms for 250k, so the previous 250k limit was truncating the picture for no
// reason; 4M vertices are 48 MB.
inline constexpr int kSceneLineVertexLimit = 4000000;

// A single sheet of seeds only fills the plane it lives in, so the screen has
// lines in a band and nothing above or below it.  A few parallel sheets spread
// over the view volume fix that without changing the density rule: the line
// budget below is divided between them, so the total stays the same.
inline constexpr int kFieldLineSeedSheets = 3;
inline constexpr float kFieldLineSheetGapFactor = 0.60f;

// Direction arrows: one every kFieldLineArrowSpacing metres of arc, only near
// enough that a six-pixel head is readable.
inline constexpr float kFieldLineArrowSpacing = 12.0f;
inline constexpr float kFieldLineArrowMaxDistance = 40.0f;
// Screen-space arc between two chevrons, in pixels: what reads well at any
// distance, without needing the world-space length of the run.
inline constexpr float kFieldLineArrowPixels = 40.0f;
inline constexpr int kFieldLineArrowVertexBudget = 12000;
// A 0.75 px chord tolerance costs roughly four times the points of the old
// 3 px one, so the ceiling moves with it: the ceiling is what bounds the ImGui
// draw call, not the smoothness.
// The chord-error simplification below keeps a straight run at two points, so
// the ceiling now covers a full screen worth of lines instead of the inner ring.
inline constexpr int kFieldLinePointBudget = 40000;
inline constexpr int kFieldLineVerticesPerPoint = 4;
inline constexpr int kFieldLineVertexBudget = kFieldLinePointBudget * kFieldLineVerticesPerPoint;
// A single polyline never exceeds this many points; a longer run is emitted as
// several polylines so one line cannot crowd out everything else.
inline constexpr int kFieldLinePathLimit = 512;

// Safety valve, not a user-facing setting: with a very high density and a very
// large view distance the seed lattice alone would be tens of thousands of
// lines.  Past this many seeds the spacing is widened until it fits, which
// lowers the density instead of stalling the game.
inline constexpr int kFieldLineSeedLimit = 6000;

// --- Equipotential overlay ---------------------------------------------------
// Surfaces of constant potential are extracted from a regular lattice that
// spans the view sphere.  Sixteen cells across the diameter is 12.5 m at the
// default 100 m view distance: coarse enough that one fill costs about five
// thousand field evaluations, fine enough that the shape of the surfaces is
// readable.
// 16 cells over twice the view distance is a 12.5 m cell at 100 m: the
// extracted surface is a 12 m polygon soup and looks like one.  24 cells costs
// 3.4x the samples and makes the silhouette round.
inline constexpr int kEquipotentialCells = 24;
inline constexpr float kEquipotentialSampleBudgetSeconds = 0.004f;

// Only the levels within this many spacing steps of the ball's own potential are
// drawn.  Seven translucent sheets are already a wash over the whole screen, and
// a potential that grows with height produces one sheet every metre; the band
// keeps the spacing the author asked for while bounding what is on screen.
inline constexpr int kEquipotentialBandHalf = 3;
// How far (in level steps) the ball has to leave the centre of its level before the
// band is re-extracted.  Without it a ball rolling on a level boundary re-extracted
// the whole band (36000 triangles) a dozen times a second.
inline constexpr float kEquipotentialBandHysteresis = 0.15f;
// The 3D line buffer is rebuilt in stages, at most this many milliseconds per frame.
// A single 8 ms rebuild every 0.6 spacings of travel was the last visible hitch.
inline constexpr float kSceneRebuildBudgetMs = 2.5f;
// Absolute cap on traced lines.  The per-plane seed limit bounds one anchor, not the
// total: lines are only retired once the camera leaves them behind, so a dense
// lattice could otherwise creep past every budget.
inline constexpr size_t kFieldLineMaxLines = 20000;
// With the GPU tracer validated the budget can grow by an order of magnitude: the
// trace is one dispatch plus one readback per batch instead of per line.
// Hard ceiling on the number of field lines regardless of the budget below; it only
// exists so that a pathological density cannot walk the 32-bit process into an
// out-of-memory crash.
inline constexpr size_t kFieldLineMaxLinesHard = 400000;
// Memory the traced lines may use.  This is the *only* real limit on the line count:
// the lattice is widened until 3.14 R^2 / spacing^2 lines fit, and the number of
// lines is then whatever the geometry and the density ask for.
inline constexpr size_t kFieldLineBudgetBytes = 192u * 1024u * 1024u;
// The sheet frame (the basis the seed lattice is expressed in) may only be replaced by
// restarting the cache, because a rotating basis moves every seed: rolling would then
// pile up duplicates.  30 degrees is rare enough that it does not happen in normal play.
inline constexpr float kFieldLineFrameResetCosine = 0.866f;
// Points kept per traced line.  The raw trace can produce kFieldLineMaxSteps of them
// (2.8 KB per line); decimating to this bound keeps the cache inside the 32-bit
// address space, and the draw path simplifies further in screen space.
inline constexpr size_t kFieldLineStoredPoints = 48;
// Douglas-Peucker tolerance for the stored polyline, as a fraction of the view distance
// (0.2 m at 100 m).  The draw path still simplifies in screen space on top of this.
inline constexpr float kFieldLineStoredTolerance = 0.002f;
// With the GPU tracer the pending queue drains a whole batch per dispatch, so the
// backpressure limit is much higher than on the CPU path.
inline constexpr int kFieldLineMaxPendingGpu = 12000;
// Lines per compute dispatch.  Kept modest on purpose: the cost of a batch is the
// readback, and its size grows linearly with this number.
// One batch is submitted per frame and collected on the next, so this is the whole
// per-frame throughput: 1024 lines/frame at 60 fps is ~60k lines/s with no stall.
inline constexpr int kGpuTraceBatchLines = 1024;
// A GPU batch that costs more than this is halved, so a slow readback degrades into
// more, smaller batches instead of a frame hitch.
// A batch is only considered slow above this; the batch size then halves, but only
// after two slow batches in a row (one heavy frame used to collapse 256 into 32 and the
// pending queue never drained again).
inline constexpr float kGpuTraceBatchSlowMs = 14.0f;
// Mean deviation (metres) between the GPU batch and the same fixed-step scheme on the
// exact CPU field above which the GPU tracer is rejected for the session.
inline constexpr float kGpuTraceValidationTolerance = 0.35f;
// Stop seeding while this many lines are still untraced: the pending list used to
// reach tens of thousands, and the overlay then spent every frame tracing lines that
// were not even on screen yet.
inline constexpr int kFieldLineMaxPending = 4000;
// Do not start a staged rebuild in a frame where tracing already spent this much:
// the two together were the 6.7 ms peak.
inline constexpr float kFieldLineRebuildDeferTraceMs = 1.5f;

// Drawing budget.  A band of levels still produces thousands of triangles; past
// this many the ones farthest from the camera are dropped (the nearest are kept,
// then painted far to near) so the overlay stays a diagnostic instead of a
// second renderer.  Three ImGui vertices per triangle: the filled surfaces are
// drawn with the anti-aliased fill disabled.
inline constexpr int kEquipotentialTriangleBudget = 6000;
inline constexpr int kEquipotentialVerticesPerTriangle = 3;
inline constexpr int kEquipotentialVertexBudget =
        kEquipotentialTriangleBudget * kEquipotentialVerticesPerTriangle;

// Alpha of one sheet.  At 46/255 seven overlapping sheets were 98% opaque; this
// keeps the stack a tint (about 30%) while a single sheet is still visible.
// 12/255 was 4.7% per sheet: seven stacked sheets still read as "nothing" on a
// bright outdoor level.  28 is the same idea, actually visible.
inline constexpr int kEquipotentialSurfaceAlpha = 20;
// One Laplacian pass, half way to the neighbour average: enough to round the
// tetrahedral silhouette, small enough that the surface keeps its position.
inline constexpr float kEquipotentialSmoothBlend = 0.5f;

// The triangles are painted far to near, so their order only has to follow the
// camera when it actually moved.
inline constexpr float kEquipotentialResortDistance = 2.0f;

// Extraction still stops here: the band is picked at draw time out of whatever
// the lattice produced.
inline constexpr int kEquipotentialMaxTriangles = 16000;
// A re-extraction above this cost throttles the next one: the marching pass runs on the
// render thread and is the only remaining unbudgeted work in the overlay.
inline constexpr float kEquipotentialRebuildBudgetMs = 3.0f;
inline constexpr int kEquipotentialMaxLevels = 64;

} // namespace fg::core
