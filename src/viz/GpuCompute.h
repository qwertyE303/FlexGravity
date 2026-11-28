#pragma once

#include "core/Math.h"

#include <functional>
#include <vector>

// Optional D3D11 compute backend, created inside the game process.
//
// The engine only exposes DirectX 8, but a second, independent D3D11 device can be
// created in the same (32-bit) process.  It needs no window and shares no resource
// with the engine, so it can never draw into the frame -- what it can do is compute
// and hand the result back through a readback.  Rendering therefore stays on the
// engine path, which owns the depth buffer; only trace data could come from the GPU.
//
// This stage deliberately draws nothing and changes nothing: it builds a gradient
// lookup table of the live field, integrates a batch of streamlines on the GPU and
// reports how far that result is from the CPU tracer.  Only a comparable result
// justifies moving the real tracing onto it.
class GpuCompute {
public:
    using Sampler = std::function<VxVector(const VxVector &)>;

    bool Initialize();
    void Shutdown();

    bool Ready() const { return m_Ready; }
    const char *Status() const { return m_Status; }

    // Builds the gradient LUT over [min, max] and traces the seeds with a fixed-step
    // normalised RK4.  The output is seed-major: seed * steps + step.
    bool Trace(const Sampler &sample, const VxVector &min, const VxVector &max,
               const std::vector<VxVector> &seeds, float step, int steps,
               std::vector<VxVector> &points);

    // Two-stage pipeline.  Submit queues a batch and returns immediately: the dispatch
    // and the copy into the staging buffer run asynchronously, so the render thread does
    // not wait for the GPU at all.  Collect reads the batch back a frame later, when the
    // wait is already over.  One batch may be in flight; a second Submit before Collect
    // is rejected.
    bool Submit(const Sampler &sample, const VxVector &min, const VxVector &max,
                const std::vector<VxVector> &seeds, float step, int steps);
    bool Collect(std::vector<VxVector> &points, int &seedCount, int &stepsOut);
    bool HasPending() const { return m_PendingStaging != nullptr; }
    // The tracer must not run while the lattice is being rebuilt: the bound texture still
    // describes the previous box, so samples would be taken in the wrong place.
    bool LatticeReady() const { return !m_LatticeBuilding; }
    // Advances an incremental lattice build by one slice batch.  The caller must pump
    // this while !LatticeReady(): the build is what makes it ready, and Submit (the other
    // caller of BuildLattice) is skipped in exactly that state.
    void PumpLattice(const Sampler &sample, const VxVector &min, const VxVector &max);

    int LatticeSize() const { return m_LatticeSize; }
    int LatticeBuilds() const { return m_LatticeBuilds; }
    float LatticeBuildMs() const { return m_LatticeBuildMs; }
    float LastDispatchMs() const { return m_LastDispatchMs; }
    float LastReadbackMs() const { return m_LastReadbackMs; }

private:
    bool EnsureShaders();
    // Rebuilds the lattice only when the requested box differs from the cached one:
    // a batch call must not pay for 100k field samples.
    bool BuildLattice(const Sampler &sample, const VxVector &min, const VxVector &max);

    VxVector m_LatticeMin = VxVector(0.0f, 0.0f, 0.0f);
    VxVector m_LatticeMax = VxVector(0.0f, 0.0f, 0.0f);
    int m_LatticeBuilds = 0;

    // A full lattice costs 110k exact field samples (~11 ms), which was the single
    // biggest frame spike while rolling.  The build is therefore spread over several
    // frames into this staging array, and the tracer keeps using the previous texture
    // until the new one is complete (the box moves a fraction of its size at a time, so
    // the stale lattice is a good approximation for those few frames).
    bool m_LatticeBuilding = false;
    int m_BuildDim = 0;
    int m_BuildZ = 0;
    VxVector m_BuildMin = VxVector(0.0f, 0.0f, 0.0f);
    VxVector m_BuildMax = VxVector(0.0f, 0.0f, 0.0f);
    std::vector<float> m_BuildData;

    void *m_Device = nullptr;
    void *m_Context = nullptr;
    void *m_CS = nullptr;
    void *m_Sampler = nullptr;
    void *m_ConstantBuffer = nullptr;
    void *m_FieldTexture = nullptr;
    void *m_FieldView = nullptr;
    bool m_Ready = false;
    const char *m_Status = "not initialised";
    int m_LatticeSize = 0;
    float m_LatticeBuildMs = 0.0f;
    float m_LastDispatchMs = 0.0f;
    float m_LastReadbackMs = 0.0f;

    // Resources of the batch in flight, kept until Collect.
    void *m_PendingStaging = nullptr;
    void *m_PendingOutput = nullptr;
    void *m_PendingSeedBuffer = nullptr;
    void *m_PendingSeedView = nullptr;
    void *m_PendingOutputView = nullptr;
    int m_PendingSeeds = 0;
    int m_PendingSteps = 0;
};
