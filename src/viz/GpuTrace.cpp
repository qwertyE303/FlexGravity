#include "mod/FlexGravityMod.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace {
using TraceClock = std::chrono::steady_clock;

float MsSince(const TraceClock::time_point &start) {
    return std::chrono::duration<float, std::milli>(TraceClock::now() - start).count();
}
} // namespace

// One-shot D3D11 compute probe.
//
// Two questions have to be answered before the real tracing can move to the GPU:
// does a second D3D11 device work inside this (32-bit, DirectX 8) process at all,
// and does a gradient lattice plus fixed-step RK4 reproduce what the CPU tracer does?
// This routine answers both and logs the numbers; it changes nothing on screen.
void FlexGravityMod::RunGpuTraceSelfTest() {
    if (!m_GpuCompute) {
        m_GpuCompute = std::make_unique<GpuCompute>();
    }
    if (!m_GpuCompute->Initialize()) {
        LogWarn("gpu compute: unavailable (%s), staying on the CPU tracer",
                  m_GpuCompute->Status());
        return;
    }
    CKRenderContext *renderContext = m_BML ? m_BML->GetRenderContext() : nullptr;
    CK3dEntity *ball = FindActiveBall();
    if (!renderContext || !ball) {
        return;
    }
    const VxVector centre = ball->GetWorldMatrix() * VxVector(0.0f, 0.0f, 0.0f);
    const float extent = (m_DebugViewDistance > 1.0f ? m_DebugViewDistance : 1.0f) * 1.1f;
    const VxVector min(centre.x - extent, centre.y - extent, centre.z - extent);
    const VxVector max(centre.x + extent, centre.y + extent, centre.z + extent);
    const GpuCompute::Sampler sample = [this](const VxVector &point) {
        return SampleFieldAtPoint(point);
    };

    // Seeds on a small lattice around the ball: enough to be representative, small
    // enough that the readback stays comparable to a single trace batch.
    std::vector<VxVector> seeds;
    const int grid = 6;
    const float spacing = 4.0f;
    for (int z = 0; z < grid; ++z) {
        for (int y = 0; y < grid; ++y) {
            for (int x = 0; x < grid; ++x) {
                seeds.push_back(VxVector(centre.x + (static_cast<float>(x) - grid * 0.5f) * spacing,
                                         centre.y + (static_cast<float>(y) - grid * 0.5f) * spacing,
                                         centre.z + (static_cast<float>(z) - grid * 0.5f) * spacing));
            }
        }
    }

    const float step = 0.25f;
    const int steps = 64;
    std::vector<VxVector> gpuPoints;
    const auto start = TraceClock::now();
    const bool traced = m_GpuCompute->Trace(sample, min, max, seeds, step, steps, gpuPoints);
    const float totalMs = MsSince(start);
    if (!traced || gpuPoints.size() != seeds.size() * static_cast<size_t>(steps)) {
        LogWarn("gpu compute: trace failed (%s)", m_GpuCompute->Status());
        return;
    }

    // CPU reference: the identical fixed-step normalised RK4, but on the exact field.
    const auto direction = [this](const VxVector &point) {
        const VxVector gradient = SampleFieldAtPoint(point);
        const float length = std::sqrt(LengthSquared(gradient));
        if (!(length > 1.0e-6f)) {
            return VxVector(0.0f, 0.0f, 0.0f);
        }
        return Scale(gradient, 1.0f / length);
    };
    const auto cpuStart = TraceClock::now();
    double maximum = 0.0;
    double sum = 0.0;
    size_t samples = 0;
    for (size_t seed = 0; seed < seeds.size(); ++seed) {
        VxVector position = seeds[seed];
        for (int stepIndex = 0; stepIndex < steps; ++stepIndex) {
            const VxVector k1 = direction(position);
            const VxVector k2 = direction(Add(position, Scale(k1, step * 0.5f)));
            const VxVector k3 = direction(Add(position, Scale(k2, step * 0.5f)));
            const VxVector k4 = direction(Add(position, Scale(k3, step)));
            position = Add(position, Scale(Add(Add(k1, Scale(k2, 2.0f)),
                                              Add(Scale(k3, 2.0f), k4)),
                                          step / 6.0f));
            const VxVector &gpuPoint = gpuPoints[seed * static_cast<size_t>(steps) +
                                                 static_cast<size_t>(stepIndex)];
            const double deviation = std::sqrt(LengthSquared(Subtract(gpuPoint, position)));
            maximum = (std::max)(maximum, deviation);
            sum += deviation;
            ++samples;
        }
    }
    const float cpuMs = MsSince(cpuStart);
    m_GpuTraceDeviation = static_cast<float>(maximum);
    // Within a lattice cell the interpolation error dominates, so a mean deviation
    // well below a spacing means the GPU result is a usable streamline.
    m_GpuTraceUsable = samples > 0 && (sum / static_cast<double>(samples)) < 0.5;
    LogWarn("gpu compute: ready lut=%d (%.1f ms) seeds=%zu steps=%d dispatch=%.2f ms "
              "readback=%.2f ms total=%.2f ms | cpuRef=%.2f ms | dev max=%.3f m mean=%.3f m "
              "usable=%d",
              m_GpuCompute->LatticeSize(), m_GpuCompute->LatticeBuildMs(), seeds.size(), steps,
              m_GpuCompute->LastDispatchMs(), m_GpuCompute->LastReadbackMs(), totalMs, cpuMs,
              maximum, samples > 0 ? sum / static_cast<double>(samples) : 0.0,
              m_GpuTraceUsable ? 1 : 0);
}
