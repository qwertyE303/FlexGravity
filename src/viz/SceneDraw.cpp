#include "viz/SceneDraw.h"

#include <algorithm>

namespace {
// 0xAARRGGBB, the layout the engine expects in the per-vertex diffuse colour.
constexpr CKDWORD kFlatLineColor = 0xFFEB4646u;
} // namespace

bool SceneDraw::Begin(CKRenderContext *context) {
    m_LastVertices = 0;
    m_LastCalls = 0;
    m_Error = "";
    m_Blended = false;
    m_Context = context;
    if (!context) {
        m_Error = "no render context";
        return false;
    }

    m_SavedZEnable = context->GetState(VXRENDERSTATE_ZENABLE);
    m_SavedZWrite = context->GetState(VXRENDERSTATE_ZWRITEENABLE);
    m_SavedAlphaBlend = context->GetState(VXRENDERSTATE_ALPHABLENDENABLE);
    m_SavedSrcBlend = context->GetState(VXRENDERSTATE_SRCBLEND);
    m_SavedDestBlend = context->GetState(VXRENDERSTATE_DESTBLEND);
    m_SavedCull = context->GetState(VXRENDERSTATE_CULLMODE);
    m_SavedLighting = context->GetState(VXRENDERSTATE_LIGHTING);
    m_SavedFog = context->GetState(VXRENDERSTATE_FOGENABLE);
    m_SavedZBias = context->GetState(VXRENDERSTATE_ZBIAS);
    m_SavedAlphaTest = context->GetState(VXRENDERSTATE_ALPHATESTENABLE);
    m_SavedWorld = context->GetWorldTransformationMatrix();
    m_StatesSaved = true;

    // The engine leaves the last drawn sprite's texture bound, and the fixed
    // pipeline multiplies the vertex colour by it: that is exactly the "lines
    // flicker between red and black" symptom.  Bound textures are cleared for
    // this draw; every later draw sets its own, so nothing has to be restored.
    for (int stage = 0; stage < 4; ++stage) {
        context->SetTexture(nullptr, FALSE, stage);
    }
    // The surfaces are blended at 10/255 alpha; a leftover alpha test would discard
    // every one of their fragments.
    context->SetState(VXRENDERSTATE_ALPHATESTENABLE, FALSE);

    // Vertices are handed over in world space, so the world matrix has to be the
    // identity: the engine leaves the last drawn entity's matrix behind.
    VxMatrix identity;
    identity.SetIdentity();
    context->SetWorldTransformationMatrix(identity);

    context->SetState(VXRENDERSTATE_ZENABLE, TRUE);
    context->SetState(VXRENDERSTATE_ZWRITEENABLE, TRUE);
    context->SetState(VXRENDERSTATE_ALPHABLENDENABLE, FALSE);
    context->SetState(VXRENDERSTATE_LIGHTING, FALSE);
    context->SetState(VXRENDERSTATE_FOGENABLE, FALSE);
    context->SetState(VXRENDERSTATE_CULLMODE, VXCULL_NONE);
    context->SetState(VXRENDERSTATE_ZBIAS, 0);
    return true;
}

void SceneDraw::RestoreBlend() {
    if (!m_Context || !m_Blended) {
        return;
    }
    m_Context->SetState(VXRENDERSTATE_ALPHABLENDENABLE, m_SavedAlphaBlend);
    m_Context->SetState(VXRENDERSTATE_SRCBLEND, m_SavedSrcBlend);
    m_Context->SetState(VXRENDERSTATE_DESTBLEND, m_SavedDestBlend);
    m_Blended = false;
}

void SceneDraw::End() {
    if (!m_Context) {
        return;
    }
    RestoreBlend();
    if (m_StatesSaved) {
        m_Context->SetState(VXRENDERSTATE_ZENABLE, m_SavedZEnable);
        m_Context->SetState(VXRENDERSTATE_ZWRITEENABLE, m_SavedZWrite);
        m_Context->SetState(VXRENDERSTATE_ALPHABLENDENABLE, m_SavedAlphaBlend);
        m_Context->SetState(VXRENDERSTATE_SRCBLEND, m_SavedSrcBlend);
        m_Context->SetState(VXRENDERSTATE_DESTBLEND, m_SavedDestBlend);
        m_Context->SetState(VXRENDERSTATE_CULLMODE, m_SavedCull);
        m_Context->SetState(VXRENDERSTATE_LIGHTING, m_SavedLighting);
        m_Context->SetState(VXRENDERSTATE_FOGENABLE, m_SavedFog);
        m_Context->SetState(VXRENDERSTATE_ZBIAS, m_SavedZBias);
        m_Context->SetState(VXRENDERSTATE_ALPHATESTENABLE, m_SavedAlphaTest);
        m_Context->SetWorldTransformationMatrix(m_SavedWorld);
    }
    m_Context = nullptr;
    m_StatesSaved = false;
}

bool SceneDraw::Lines(const VxVector *positions, const CKDWORD *colors, int vertexCount,
                      const unsigned int *indices, int indexCount, CKDWORD color) {
    return Submit(VX_LINELIST, positions, colors, vertexCount, indices, indexCount, color);
}

void SceneDraw::BlendForSurfaces() {
    if (!m_Context || m_Blended) {
        return;
    }
    m_Context->SetState(VXRENDERSTATE_ALPHABLENDENABLE, TRUE);
    m_Context->SetState(VXRENDERSTATE_SRCBLEND, VXBLEND_SRCALPHA);
    m_Context->SetState(VXRENDERSTATE_DESTBLEND, VXBLEND_INVSRCALPHA);
    m_Context->SetState(VXRENDERSTATE_ZWRITEENABLE, FALSE);
    m_Blended = true;
}

bool SceneDraw::Triangles(const VxVector *positions, int vertexCount,
                          const unsigned int *indices, int indexCount, CKDWORD color) {
    if (!m_Context) {
        return false;
    }
    if (!m_Blended) {
        m_Context->SetState(VXRENDERSTATE_ALPHABLENDENABLE, TRUE);
        m_Context->SetState(VXRENDERSTATE_SRCBLEND, VXBLEND_SRCALPHA);
        m_Context->SetState(VXRENDERSTATE_DESTBLEND, VXBLEND_INVSRCALPHA);
        m_Context->SetState(VXRENDERSTATE_ZWRITEENABLE, FALSE);
        m_Blended = true;
    }
    return Submit(VX_TRIANGLELIST, positions, nullptr, vertexCount, indices, indexCount, color);
}

bool SceneDraw::Submit(VXPRIMITIVETYPE type, const VxVector *positions, const CKDWORD *colors,
                       int vertexCount, const unsigned int *indices, int indexCount,
                       CKDWORD color) {
    if (!m_Context || !positions || !indices) {
        m_Error = "missing geometry";
        return false;
    }
    const int groupSize = type == VX_LINELIST ? 2 : 3;
    if (vertexCount <= 0 || indexCount < groupSize) {
        return false;
    }
    const CKDWORD flat = color ? color : kFlatLineColor;

    // The index list is built in vertex order, so it is monotonic: each chunk is a
    // contiguous slice of it.  Walking a cursor instead of rescanning the whole
    // list per chunk turns the O(indexCount x chunks) filter into
    // O(indexCount + chunks), which is where most of the per-frame cost went once
    // the line buffer reached a few hundred thousand vertices.
    int cursor = 0;
    for (int base = 0; base < vertexCount; base += kChunkVertices) {
        const int count = (std::min)(vertexCount - base, kChunkVertices);
        VxDrawPrimitiveData *data =
                m_Context->GetDrawPrimitiveStructure(CKRST_DP_TR_CL_VC, count);
        if (!data) {
            m_Error = "GetDrawPrimitiveStructure returned null";
            return false;
        }
        char *positionBytes = static_cast<char *>(data->PositionPtr);
        for (int index = 0; index < count; ++index) {
            *reinterpret_cast<VxVector *>(positionBytes +
                                          static_cast<size_t>(index) * data->PositionStride) =
                    positions[base + index];
        }
        if (data->ColorPtr) {
            char *colorBytes = static_cast<char *>(data->ColorPtr);
            for (int index = 0; index < count; ++index) {
                *reinterpret_cast<CKDWORD *>(colorBytes +
                                             static_cast<size_t>(index) * data->ColorStride) =
                        colors ? colors[base + index] : flat;
            }
        }

        CKWORD *chunk = m_Context->GetDrawPrimitiveIndices(indexCount);
        if (!chunk) {
            m_Error = "GetDrawPrimitiveIndices returned null";
            return false;
        }
        while (cursor + groupSize <= indexCount &&
               static_cast<int>(indices[cursor]) < base) {
            cursor += groupSize;
        }
        int used = 0;
        int probe = cursor;
        for (; probe + groupSize <= indexCount; probe += groupSize) {
            bool inside = true;
            for (int corner = 0; corner < groupSize; ++corner) {
                const int vertex = static_cast<int>(indices[probe + corner]);
                if (vertex < base || vertex >= base + count) {
                    inside = false;
                    break;
                }
            }
            if (!inside) {
                break; // later primitives live in a later chunk
            }
            for (int corner = 0; corner < groupSize; ++corner) {
                chunk[used++] = static_cast<CKWORD>(indices[probe + corner] - base);
            }
        }
        cursor = probe;
        if (used == 0) {
            continue;
        }
        if (!m_Context->DrawPrimitive(type, chunk, used, data)) {
            m_Error = "DrawPrimitive failed";
            return false;
        }
        ++m_LastCalls;
    }
    m_LastVertices += vertexCount;
    return true;
}
