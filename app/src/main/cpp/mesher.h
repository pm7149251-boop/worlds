#pragma once
#include <vector>
#include <cstdint>
#include "world_gen.h"

namespace terrain {

struct Vertex {
    float px, py, pz;
    float nx, ny, nz;
    float ao; // Baked vertex ambient occlusion [0..1] (no realtime raycasting)
};

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    float minX = 0, minY = 0, minZ = 0;
    float maxX = 0, maxY = 0, maxZ = 0;
    bool empty() const { return indices.empty(); }
};

class TerrainMesher {
public:
    static constexpr int CHUNK_CELLS = 16;

    static MeshData buildSurfaceNetsChunk(
        const WorldGenerator& gen,
        float originX, float originY, float originZ,
        float cellSize,
        bool includeCaves
    );

    static MeshData buildFarLodChunk(
        const WorldGenerator& gen,
        float originX, float originZ,
        float cellSize
    );
};

} // namespace terrain
