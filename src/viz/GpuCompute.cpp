#include "viz/GpuCompute.h"

#include <d3d11.h>
#include <d3dcompiler.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

float MsSince(const Clock::time_point &start) {
    return std::chrono::duration<float, std::milli>(Clock::now() - start).count();
}

// 48 bytes, a multiple of 16 as the constant buffer requires.  The HLSL side reads
// exactly this layout.
struct GpuParams {
    float minX, minY, minZ, cell;
    int dim, seedCount;
    float step, unused;
    int steps, pad0, pad1, pad2;
};

const char *kTraceHLSL = R"HLSL(
cbuffer Params : register(b0)
{
    float3 g_Min;      float g_Cell;
    int    g_Dim;      int   g_SeedCount;
    float  g_Step;     float g_Unused;
    int    g_Steps;    float3 g_Pad;
};

Texture3D<float4> g_Field : register(t0);
SamplerState g_Sampler : register(s0);
StructuredBuffer<float4> g_Seeds : register(t1);
RWStructuredBuffer<float4> g_Points : register(u0);

float3 GradientAt(float3 p)
{
    float3 cell = (p - g_Min) / g_Cell;
    float3 uvw = (cell + 0.5) / (float)g_Dim;
    return g_Field.SampleLevel(g_Sampler, uvw, 0).xyz;
}

float3 DirectionAt(float3 p)
{
    float3 g = GradientAt(p);
    float len = length(g);
    return len > 1.0e-6 ? g / len : float3(0.0, 0.0, 0.0);
}

[numthreads(64, 1, 1)]
void main(uint3 id : SV_DispatchThreadID)
{
    uint seed = id.x;
    if ((int)seed >= g_SeedCount) { return; }
    float3 p = g_Seeds[seed].xyz;
    for (int s = 0; s < g_Steps; ++s)
    {
        float3 k1 = DirectionAt(p);
        float3 k2 = DirectionAt(p + 0.5 * g_Step * k1);
        float3 k3 = DirectionAt(p + 0.5 * g_Step * k2);
        float3 k4 = DirectionAt(p + g_Step * k3);
        p = p + (g_Step / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
        g_Points[seed * (uint)g_Steps + (uint)s] = float4(p, 1.0);
    }
}
)HLSL";

// The class stores its COM pointers as void* (the header stays free of d3d11.h), so
// each release needs an explicit cast.
template <class T> void ReleaseTyped(void *&pointer) {
    if (pointer) {
        static_cast<T *>(pointer)->Release();
        pointer = nullptr;
    }
}

} // namespace

bool GpuCompute::Initialize() {
    if (m_Ready) {
        return true;
    }
    ID3D11Device *device = nullptr;
    ID3D11DeviceContext *context = nullptr;
    // No window, no swap chain: this device only ever runs compute shaders.
    HRESULT hr = D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, nullptr, 0,
                                   D3D11_SDK_VERSION, &device, nullptr, &context);
    if (FAILED(hr)) {
        m_Status = "no hardware D3D11 device";
        return false;
    }
    m_Device = device;
    m_Context = context;

    if (!EnsureShaders()) {
        Shutdown();
        return false;
    }

    m_Ready = true;
    m_Status = "ready";
    return true;
}

bool GpuCompute::EnsureShaders() {
    ID3D11Device *device = static_cast<ID3D11Device *>(m_Device);
    if (!device) {
        return false;
    }
    ID3DBlob *blob = nullptr;
    ID3DBlob *errors = nullptr;
    HRESULT hr = D3DCompile(kTraceHLSL, std::strlen(kTraceHLSL), "fgtrace", nullptr, nullptr, "main",
                            "cs_5_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &blob, &errors);
    if (FAILED(hr) || !blob) {
        m_Status = errors ? static_cast<const char *>(errors->GetBufferPointer())
                          : "compute shader failed to compile";
        if (errors) {
            errors->Release();
        }
        return false;
    }
    if (errors) {
        errors->Release();
    }

    ID3D11ComputeShader *shader = nullptr;
    hr = device->CreateComputeShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &shader);
    blob->Release();
    if (FAILED(hr)) {
        m_Status = "CreateComputeShader failed";
        return false;
    }
    m_CS = shader;

    D3D11_SAMPLER_DESC samplerDesc = {};
    samplerDesc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    samplerDesc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    samplerDesc.MaxLOD = D3D11_FLOAT32_MAX;
    ID3D11SamplerState *sampler = nullptr;
    if (FAILED(device->CreateSamplerState(&samplerDesc, &sampler))) {
        m_Status = "CreateSamplerState failed";
        return false;
    }
    m_Sampler = sampler;

    D3D11_BUFFER_DESC cbDesc = {};
    cbDesc.ByteWidth = sizeof(GpuParams);
    cbDesc.Usage = D3D11_USAGE_DYNAMIC;
    cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    cbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    ID3D11Buffer *constantBuffer = nullptr;
    if (FAILED(device->CreateBuffer(&cbDesc, nullptr, &constantBuffer))) {
        m_Status = "constant buffer creation failed";
        return false;
    }
    m_ConstantBuffer = constantBuffer;
    return true;
}

bool GpuCompute::BuildLattice(const Sampler &sample, const VxVector &min, const VxVector &max) {
    ID3D11Device *device = static_cast<ID3D11Device *>(m_Device);
    if (!device || !sample) {
        return false;
    }
    const float slack = 0.5f * (max.x - min.x) * 0.02f;
    const auto sameBox = [&](const VxVector &lo, const VxVector &hi) -> bool {
        return std::fabs(min.x - lo.x) <= slack && std::fabs(max.x - hi.x) <= slack &&
               std::fabs(min.y - lo.y) <= slack && std::fabs(max.y - hi.y) <= slack &&
               std::fabs(min.z - lo.z) <= slack && std::fabs(max.z - hi.z) <= slack;
    };
    // A cached lattice is reused while the box stays close enough that every point of
    // interest is still well inside it.  A build in progress means "not ready", even if
    // the box matches the still-bound texture: returning true here would leave
    // m_LatticeBuilding set forever.
    if (!m_LatticeBuilding && m_LatticeSize > 0 && m_FieldView &&
        sameBox(m_LatticeMin, m_LatticeMax)) {
        return true;
    }
    const int dim = 48;
    const float cellX = (max.x - min.x) / static_cast<float>(dim);
    const float cellY = (max.y - min.y) / static_cast<float>(dim);
    const float cellZ = (max.z - min.z) / static_cast<float>(dim);
    const float cell = (std::max)(cellX, (std::max)(cellY, cellZ));
    if (!(cell > 1.0e-4f)) {
        m_Status = "field range too small for a lattice";
        return false;
    }

    // Spread the 110k samples over several frames.  The tracer keeps using the previous
    // texture meanwhile: the box only moves a fraction of its size between rebuilds, so
    // the stale lattice is a good approximation for the handful of frames it takes.
    if (!m_LatticeBuilding || !sameBox(m_BuildMin, m_BuildMax)) {
        m_BuildMin = min;
        m_BuildMax = max;
        m_BuildDim = dim;
        m_BuildZ = 0;
        m_BuildData.assign(static_cast<size_t>(dim) * dim * dim * 4, 0.0f);
        m_LatticeBuilding = true;
    }
    const auto start = Clock::now();
    // The very first lattice has no predecessor to fall back on, so it is built in one
    // call (the level-entry hitch); later ones use 6 of the 48 slices per frame.
    const int slicesThisCall = m_FieldView ? 6 : m_BuildDim;
    for (int slice = 0; slice < slicesThisCall && m_BuildZ < m_BuildDim; ++slice, ++m_BuildZ) {
        const int z = m_BuildZ;
        size_t cursor = static_cast<size_t>(z) * static_cast<size_t>(dim) * dim * 4;
        for (int y = 0; y < dim; ++y) {
            for (int x = 0; x < dim; ++x) {
                const VxVector point(m_BuildMin.x + (static_cast<float>(x) + 0.5f) * cellX,
                                     m_BuildMin.y + (static_cast<float>(y) + 0.5f) * cellY,
                                     m_BuildMin.z + (static_cast<float>(z) + 0.5f) * cellZ);
                const VxVector gradient = sample(point);
                m_BuildData[cursor++] = gradient.x;
                m_BuildData[cursor++] = gradient.y;
                m_BuildData[cursor++] = gradient.z;
                m_BuildData[cursor++] = 0.0f;
            }
        }
    }
    m_LatticeBuildMs = MsSince(start);
    if (m_BuildZ < m_BuildDim) {
        // Not ready yet: the caller keeps tracing against the previous lattice.
        return true;
    }

    ReleaseTyped<ID3D11ShaderResourceView>(m_FieldView);
    if (m_FieldTexture) {
        static_cast<ID3D11Texture3D *>(m_FieldTexture)->Release();
        m_FieldTexture = nullptr;
    }

    D3D11_TEXTURE3D_DESC textureDesc = {};
    textureDesc.Width = static_cast<UINT>(dim);
    textureDesc.Height = static_cast<UINT>(dim);
    textureDesc.Depth = static_cast<UINT>(dim);
    textureDesc.MipLevels = 1;
    textureDesc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    textureDesc.Usage = D3D11_USAGE_IMMUTABLE;
    textureDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    D3D11_SUBRESOURCE_DATA init = {};
    init.pSysMem = m_BuildData.data();
    init.SysMemPitch = static_cast<UINT>(dim) * 16u;
    init.SysMemSlicePitch = static_cast<UINT>(dim) * static_cast<UINT>(dim) * 16u;
    ID3D11Texture3D *texture = nullptr;
    if (FAILED(device->CreateTexture3D(&textureDesc, &init, &texture))) {
        m_Status = "CreateTexture3D failed";
        return false;
    }
    m_FieldTexture = texture;
    ID3D11ShaderResourceView *view = nullptr;
    if (FAILED(device->CreateShaderResourceView(texture, nullptr, &view))) {
        m_Status = "lattice SRV creation failed";
        return false;
    }
    m_FieldView = view;
    m_LatticeSize = dim;
    m_LatticeMin = m_BuildMin;
    m_LatticeMax = m_BuildMax;
    m_LatticeBuilding = false;
    m_BuildZ = 0;
    std::vector<float>().swap(m_BuildData);
    ++m_LatticeBuilds;
    return true;
}
bool GpuCompute::Trace(const Sampler &sample, const VxVector &min, const VxVector &max,
                       const std::vector<VxVector> &seeds, float step, int steps,
                       std::vector<VxVector> &points) {
    if (!Submit(sample, min, max, seeds, step, steps)) {
        return false;
    }
    int seedCount = 0;
    int stepsOut = 0;
    return Collect(points, seedCount, stepsOut);
}

bool GpuCompute::Submit(const Sampler &sample, const VxVector &min, const VxVector &max,
                        const std::vector<VxVector> &seeds, float step, int steps) {
    if (m_PendingStaging) {
        return false;
    }
    if (!Initialize()) {
        return false;
    }
    ID3D11Device *device = static_cast<ID3D11Device *>(m_Device);
    ID3D11DeviceContext *context = static_cast<ID3D11DeviceContext *>(m_Context);
    if (!device || !context || seeds.empty() || steps <= 0 || !(step > 0.0f)) {
        m_Status = "bad trace request";
        return false;
    }
    if (!BuildLattice(sample, min, max)) {
        return false;
    }

    const UINT seedCount = static_cast<UINT>(seeds.size());
    std::vector<float> seedData(seedCount * 4, 0.0f);
    for (UINT index = 0; index < seedCount; ++index) {
        seedData[index * 4 + 0] = seeds[index].x;
        seedData[index * 4 + 1] = seeds[index].y;
        seedData[index * 4 + 2] = seeds[index].z;
        seedData[index * 4 + 3] = 1.0f;
    }

    D3D11_BUFFER_DESC seedDesc = {};
    seedDesc.Usage = D3D11_USAGE_IMMUTABLE;
    seedDesc.ByteWidth = seedCount * 16u;
    seedDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    seedDesc.StructureByteStride = 16u;
    D3D11_SUBRESOURCE_DATA seedInit = {};
    seedInit.pSysMem = seedData.data();
    ID3D11Buffer *seedBuffer = nullptr;
    if (FAILED(device->CreateBuffer(&seedDesc, &seedInit, &seedBuffer))) {
        m_Status = "seed buffer creation failed";
        return false;
    }
    D3D11_SHADER_RESOURCE_VIEW_DESC seedViewDesc = {};
    seedViewDesc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    seedViewDesc.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
    seedViewDesc.Buffer.FirstElement = 0;
    seedViewDesc.Buffer.NumElements = seedCount;
    ID3D11ShaderResourceView *seedView = nullptr;
    if (FAILED(device->CreateShaderResourceView(seedBuffer, &seedViewDesc, &seedView))) {
        seedBuffer->Release();
        m_Status = "seed SRV creation failed";
        return false;
    }

    const UINT pointCount = seedCount * static_cast<UINT>(steps);
    D3D11_BUFFER_DESC outputDesc = {};
    outputDesc.Usage = D3D11_USAGE_DEFAULT;
    outputDesc.ByteWidth = pointCount * 16u;
    outputDesc.BindFlags = D3D11_BIND_UNORDERED_ACCESS;
    outputDesc.StructureByteStride = 16u;
    ID3D11Buffer *outputBuffer = nullptr;
    if (FAILED(device->CreateBuffer(&outputDesc, nullptr, &outputBuffer))) {
        seedView->Release();
        seedBuffer->Release();
        m_Status = "output buffer creation failed";
        return false;
    }
    D3D11_UNORDERED_ACCESS_VIEW_DESC uavDesc = {};
    uavDesc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    uavDesc.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
    uavDesc.Buffer.FirstElement = 0;
    uavDesc.Buffer.NumElements = pointCount;
    ID3D11UnorderedAccessView *outputView = nullptr;
    if (FAILED(device->CreateUnorderedAccessView(outputBuffer, &uavDesc, &outputView))) {
        outputBuffer->Release();
        seedView->Release();
        seedBuffer->Release();
        m_Status = "output UAV creation failed";
        return false;
    }

    D3D11_BUFFER_DESC stagingDesc = {};
    stagingDesc.Usage = D3D11_USAGE_STAGING;
    stagingDesc.ByteWidth = pointCount * 16u;
    stagingDesc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ID3D11Buffer *stagingBuffer = nullptr;
    if (FAILED(device->CreateBuffer(&stagingDesc, nullptr, &stagingBuffer))) {
        outputView->Release();
        outputBuffer->Release();
        seedView->Release();
        seedBuffer->Release();
        m_Status = "staging buffer creation failed";
        return false;
    }

    GpuParams params = {};
    // Describe the lattice that is bound right now, not the box the caller asked for: a
    // rebuild in flight still leaves the previous texture bound, and using the requested
    // box against it would sample the field at the wrong place.
    params.minX = m_LatticeMin.x;
    params.minY = m_LatticeMin.y;
    params.minZ = m_LatticeMin.z;
    const int latticeDimNow = m_LatticeSize > 0 ? m_LatticeSize : 48;
    params.cell = (std::max)((m_LatticeMax.x - m_LatticeMin.x),
                             (std::max)((m_LatticeMax.y - m_LatticeMin.y),
                                        (m_LatticeMax.z - m_LatticeMin.z))) /
                  static_cast<float>(latticeDimNow);
    params.dim = latticeDimNow;
    params.seedCount = static_cast<int>(seedCount);
    params.step = step;
    params.steps = steps;

    D3D11_MAPPED_SUBRESOURCE mapped = {};
    ID3D11Buffer *constantBuffer = static_cast<ID3D11Buffer *>(m_ConstantBuffer);
    if (FAILED(context->Map(constantBuffer, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped))) {
        stagingBuffer->Release();
        outputView->Release();
        outputBuffer->Release();
        seedView->Release();
        seedBuffer->Release();
        m_Status = "constant buffer map failed";
        return false;
    }
    std::memcpy(mapped.pData, &params, sizeof(params));
    context->Unmap(constantBuffer, 0);

    ID3D11ShaderResourceView *field = static_cast<ID3D11ShaderResourceView *>(m_FieldView);
    ID3D11SamplerState *sampler = static_cast<ID3D11SamplerState *>(m_Sampler);
    context->CSSetShader(static_cast<ID3D11ComputeShader *>(m_CS), nullptr, 0);
    context->CSSetConstantBuffers(0, 1, &constantBuffer);
    context->CSSetShaderResources(0, 1, &field);
    context->CSSetShaderResources(1, 1, &seedView);
    context->CSSetSamplers(0, 1, &sampler);
    context->CSSetUnorderedAccessViews(0, 1, &outputView, nullptr);

    const auto dispatchStart = Clock::now();
    context->Dispatch((seedCount + 63u) / 64u, 1, 1);
    context->CopyResource(stagingBuffer, outputBuffer);
    m_LastDispatchMs = MsSince(dispatchStart);

    (void)pointCount;

    // Unbind now, so the next dispatch cannot trip over a view that Collect releases.
    ID3D11ShaderResourceView *noViews[2] = {nullptr, nullptr};
    context->CSSetShaderResources(0, 2, noViews);
    ID3D11UnorderedAccessView *noUav = nullptr;
    context->CSSetUnorderedAccessViews(0, 1, &noUav, nullptr);
    context->CSSetShader(nullptr, nullptr, 0);

    // The batch stays in flight: the GPU runs the dispatch and the copy while the frame
    // continues, and Collect picks the result up a frame later when there is nothing to
    // wait for.
    m_PendingStaging = stagingBuffer;
    m_PendingOutput = outputBuffer;
    m_PendingSeedBuffer = seedBuffer;
    m_PendingSeedView = seedView;
    m_PendingOutputView = outputView;
    m_PendingSeeds = static_cast<int>(seedCount);
    m_PendingSteps = steps;
    return true;
}

void GpuCompute::PumpLattice(const Sampler &sample, const VxVector &min, const VxVector &max) {
    BuildLattice(sample, min, max);
}

bool GpuCompute::Collect(std::vector<VxVector> &points, int &seedCount, int &stepsOut) {
    ID3D11DeviceContext *context = static_cast<ID3D11DeviceContext *>(m_Context);
    if (!context || !m_PendingStaging) {
        return false;
    }
    ID3D11Buffer *stagingBuffer = static_cast<ID3D11Buffer *>(m_PendingStaging);
    const UINT pointCount = static_cast<UINT>(m_PendingSeeds) * static_cast<UINT>(m_PendingSteps);
    const auto readbackStart = Clock::now();
    D3D11_MAPPED_SUBRESOURCE mapped = {};
    bool mappedOk = false;
    if (SUCCEEDED(context->Map(stagingBuffer, 0, D3D11_MAP_READ, 0, &mapped))) {
        mappedOk = true;
        const float *source = static_cast<const float *>(mapped.pData);
        points.resize(pointCount);
        for (UINT index = 0; index < pointCount; ++index) {
            points[index] = VxVector(source[index * 4 + 0], source[index * 4 + 1],
                                     source[index * 4 + 2]);
        }
        context->Unmap(stagingBuffer, 0);
    } else {
        m_Status = "staging map failed";
    }
    m_LastReadbackMs = MsSince(readbackStart);
    seedCount = m_PendingSeeds;
    stepsOut = m_PendingSteps;

    static_cast<ID3D11Buffer *>(m_PendingStaging)->Release();
    static_cast<ID3D11UnorderedAccessView *>(m_PendingOutputView)->Release();
    static_cast<ID3D11Buffer *>(m_PendingOutput)->Release();
    static_cast<ID3D11ShaderResourceView *>(m_PendingSeedView)->Release();
    static_cast<ID3D11Buffer *>(m_PendingSeedBuffer)->Release();
    m_PendingStaging = nullptr;
    m_PendingOutput = nullptr;
    m_PendingSeedView = nullptr;
    m_PendingOutputView = nullptr;
    m_PendingSeedBuffer = nullptr;
    m_PendingSeeds = 0;
    m_PendingSteps = 0;
    return mappedOk && !points.empty();
}

void GpuCompute::Shutdown() {
    ReleaseTyped<ID3D11ShaderResourceView>(m_FieldView);
    ReleaseTyped<ID3D11Texture3D>(m_FieldTexture);
    ReleaseTyped<ID3D11Buffer>(m_ConstantBuffer);
    ReleaseTyped<ID3D11SamplerState>(m_Sampler);
    ReleaseTyped<ID3D11ComputeShader>(m_CS);
    ReleaseTyped<ID3D11DeviceContext>(m_Context);
    ReleaseTyped<ID3D11Device>(m_Device);
    m_Ready = false;
    m_Status = "shut down";
}
