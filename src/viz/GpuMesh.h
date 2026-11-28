#pragma once

#include "core/Math.h"

#include <vector>

class CKRenderContext;
class CKRenderManager;
class CKVertexBuffer;

// Persistent geometry for the engine's render context.
//
// The dynamic path (GetDrawPrimitiveStructure + DrawPrimitive) copies every vertex
// into the engine's scratch buffer on every frame.  Once the line buffer reached a
// few hundred thousand vertices that copy was a measurable part of the frame, even
// though the geometry only changes when the field lines are (re)traced.  A GpuMesh
// keeps the vertices in a CKVertexBuffer instead: upload on change, draw per frame.
//
// CKVertexBuffer::Draw takes WORD indices relative to StartVertex, so one draw call
// can address at most 65536 vertices.  The mesh is therefore split into chunks of
// kChunkVertices, each with its own buffer and its own index list; a primitive that
// would straddle two chunks is dropped (one 8 m segment per 60k vertices).
//
// Every failure is recorded in Error(): an empty string means "nothing went wrong".
class GpuMesh {
public:
    bool Upload(CKRenderManager *manager, CKRenderContext *context, const VxVector *positions,
                int vertexCount, const unsigned int *indices, int indexCount, CKDWORD color,
                VXPRIMITIVETYPE type);
    // Returns true if at least one chunk was submitted.  A device reset (CK_VB_LOST)
    // is recovered from system memory before the draw.
    bool Draw(CKRenderContext *context);
    // Destroys the device buffers.  Pass the manager: without it the buffers leak.
    void Release(CKRenderManager *manager);

    bool Empty() const { return m_Chunks.empty(); }
    int VertexCount() const { return m_VertexCount; }
    int DrawCalls() const { return m_Chunks.empty() ? 0 : static_cast<int>(m_Chunks.size()); }
    const char *Error() const { return m_Error; }

private:
    struct Chunk {
        CKVertexBuffer *buffer = nullptr;
        std::vector<VxVector> positions;
        std::vector<CKWORD> indices;
        int vertexCount = 0;
    };

    bool UploadChunk(CKRenderContext *context, Chunk &chunk);
    std::vector<Chunk> m_Chunks;
    VXPRIMITIVETYPE m_Type = VX_LINELIST;
    CKDWORD m_Color = 0xFFEB4646u;
    int m_VertexCount = 0;
    const char *m_Error = "";
    static constexpr int kChunkVertices = 60000;
};
