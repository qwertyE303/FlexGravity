#include "viz/GpuMesh.h"

#include <algorithm>

#include "CKRenderManager.h"
#include "CKVertexBuffer.h"

bool GpuMesh::Upload(CKRenderManager *manager, CKRenderContext *context, const VxVector *positions,
                     int vertexCount, const unsigned int *indices, int indexCount, CKDWORD color,
                     VXPRIMITIVETYPE type) {
    // Destroy the previous buffers properly: passing no manager used to drop the
    // pointers on the floor, which leaked a buffer set on every re-upload.
    Release(manager);
    m_Error = "";
    if (!manager || !context || !positions || !indices || vertexCount <= 0 || indexCount <= 0) {
        m_Error = "no geometry to upload";
        return false;
    }
    m_Type = type;
    m_Color = color;
    m_VertexCount = vertexCount;
    const int groupSize = type == VX_LINELIST ? 2 : 3;
    const int chunkCount = (vertexCount + kChunkVertices - 1) / kChunkVertices;
    m_Chunks.resize(static_cast<size_t>(chunkCount));

    // Assign every primitive to the chunk that holds its vertices.
    for (int index = 0; index + groupSize <= indexCount; index += groupSize) {
        const int first = static_cast<int>(indices[index]);
        const int chunk = first / kChunkVertices;
        if (chunk < 0 || chunk >= chunkCount) {
            continue;
        }
        bool inside = true;
        for (int corner = 0; corner < groupSize; ++corner) {
            const int vertex = static_cast<int>(indices[index + corner]);
            if (vertex < chunk * kChunkVertices || vertex >= (chunk + 1) * kChunkVertices) {
                inside = false;
                break;
            }
        }
        if (!inside) {
            continue;
        }
        std::vector<CKWORD> &list = m_Chunks[static_cast<size_t>(chunk)].indices;
        for (int corner = 0; corner < groupSize; ++corner) {
            list.push_back(static_cast<CKWORD>(indices[index + corner] - chunk * kChunkVertices));
        }
    }

    for (int chunkIndex = 0; chunkIndex < chunkCount; ++chunkIndex) {
        Chunk &chunk = m_Chunks[static_cast<size_t>(chunkIndex)];
        const int begin = chunkIndex * kChunkVertices;
        const int end = (std::min)(vertexCount, begin + kChunkVertices);
        chunk.vertexCount = end - begin;
        chunk.positions.assign(positions + begin, positions + end);
        if (chunk.indices.empty()) {
            continue;
        }
        chunk.buffer = manager->CreateVertexBuffer();
        if (!chunk.buffer) {
            m_Error = "CreateVertexBuffer returned null";
            Release(manager);
            return false;
        }
        if (!UploadChunk(context, chunk)) {
            Release(manager);
            return false;
        }
    }
    return true;
}

bool GpuMesh::UploadChunk(CKRenderContext *context, Chunk &chunk) {
    if (!chunk.buffer || chunk.vertexCount <= 0) {
        m_Error = "vertex buffer missing";
        return false;
    }
    if (chunk.buffer->Check(context, static_cast<CKDWORD>(chunk.vertexCount), CKRST_DP_TR_CL_VC,
                            TRUE) == CK_VB_FAILED) {
        m_Error = "vertex buffer Check failed";
        return false;
    }
    VxDrawPrimitiveData *data = chunk.buffer->Lock(context, 0,
                                                  static_cast<CKDWORD>(chunk.vertexCount),
                                                  CK_LOCK_DISCARD);
    if (!data) {
        m_Error = "vertex buffer Lock returned null";
        return false;
    }
    char *positionBytes = static_cast<char *>(data->PositionPtr);
    char *colorBytes = static_cast<char *>(data->ColorPtr);
    for (int index = 0; index < chunk.vertexCount; ++index) {
        *reinterpret_cast<VxVector *>(positionBytes +
                                      static_cast<size_t>(index) * data->PositionStride) =
                chunk.positions[static_cast<size_t>(index)];
        if (colorBytes) {
            *reinterpret_cast<CKDWORD *>(colorBytes +
                                         static_cast<size_t>(index) * data->ColorStride) = m_Color;
        }
    }
    chunk.buffer->Unlock(context);
    return true;
}

bool GpuMesh::Draw(CKRenderContext *context) {
    if (!context || m_Chunks.empty()) {
        m_Error = "nothing uploaded";
        return false;
    }
    int drew = 0;
    for (Chunk &chunk : m_Chunks) {
        if (!chunk.buffer || chunk.indices.empty()) {
            continue;
        }
        // The device can lose its buffers (resolution change, device reset): the
        // positions are still in system memory, so a re-upload is all it takes.
        if (chunk.buffer->Check(context, static_cast<CKDWORD>(chunk.vertexCount), CKRST_DP_TR_CL_VC,
                                TRUE) == CK_VB_LOST &&
            !UploadChunk(context, chunk)) {
            continue;
        }
        if (chunk.buffer->Draw(context, m_Type, chunk.indices.data(),
                               static_cast<int>(chunk.indices.size()), 0,
                               static_cast<CKDWORD>(chunk.vertexCount))) {
            ++drew;
        }
    }
    if (drew > 0) {
        m_Error = "";
        return true;
    }
    m_Error = "CKVertexBuffer::Draw failed";
    return false;
}

void GpuMesh::Release(CKRenderManager *manager) {
    for (Chunk &chunk : m_Chunks) {
        if (chunk.buffer) {
            if (manager) {
                manager->DestroyVertexBuffer(chunk.buffer);
            }
            chunk.buffer = nullptr;
        }
    }
    m_Chunks.clear();
    m_VertexCount = 0;
}
