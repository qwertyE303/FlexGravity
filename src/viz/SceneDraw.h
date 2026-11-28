#pragma once

#include "core/Math.h"

#include <vector>

// Draws world-space lines and triangles into the engine's 3D scene through
// CKRenderContext::DrawPrimitive instead of the ImGui 2D draw list.
//
// The mod's OnRender runs inside the engine frame, right after the scene, so the
// depth buffer is real: geometry drawn here is occluded by the level and by
// itself, which the 2D overlay could never do.  The CPU cost is a copy of the
// vertex data into the engine's draw structure; no projection, no clipping, no
// rasterisation on our side.
//
// Every state that is touched is saved in Begin and restored in End, and the
// world transformation is reset to identity because the engine leaves whatever
// entity it drew last.
class SceneDraw {
public:
    bool Begin(CKRenderContext *context);
    void End();

    bool Available() const { return m_Context != nullptr; }
    const char *Error() const { return m_Error; }
    int VertexCount() const { return m_LastVertices; }
    int DrawCalls() const { return m_LastCalls; }

    // Indices index into positions; colors may be null (one flat colour).
    // Indices are 32 bit here and only narrowed to the engine's WORD after the
    // chunk base is subtracted, because a whole frame of field lines has far more
    // than 65536 vertices.
    bool Lines(const VxVector *positions, const CKDWORD *colors, int vertexCount,
               const unsigned int *indices, int indexCount, CKDWORD color);
    // Blending for a persistent translucent mesh (depth test on, write off).
    void BlendForSurfaces();

    // Translucent surfaces: depth test on, depth write off, caller sorts.
    bool Triangles(const VxVector *positions, int vertexCount, const unsigned int *indices,
                   int indexCount, CKDWORD color);

private:
    bool Submit(VXPRIMITIVETYPE type, const VxVector *positions, const CKDWORD *colors,
                int vertexCount, const unsigned int *indices, int indexCount, CKDWORD color);
    void RestoreBlend();

    CKRenderContext *m_Context = nullptr;
    VxMatrix m_SavedWorld;
    CKDWORD m_SavedZEnable = 0;
    CKDWORD m_SavedZWrite = 0;
    CKDWORD m_SavedAlphaBlend = 0;
    CKDWORD m_SavedSrcBlend = 0;
    CKDWORD m_SavedDestBlend = 0;
    CKDWORD m_SavedCull = 0;
    CKDWORD m_SavedLighting = 0;
    CKDWORD m_SavedFog = 0;
    CKDWORD m_SavedZBias = 0;
    CKDWORD m_SavedAlphaTest = 0;
    bool m_StatesSaved = false;
    bool m_Blended = false;
    const char *m_Error = "";
    int m_LastVertices = 0;
    int m_LastCalls = 0;
    static constexpr int kChunkVertices = 30000;
};
