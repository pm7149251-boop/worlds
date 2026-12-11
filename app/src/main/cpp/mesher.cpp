#include "mesher.h"
#include <array>
#include <limits>

namespace terrain {

static constexpr int kCubeEdges[12][2] = {
    {0,1},{1,3},{3,2},{2,0},
    {4,5},{5,7},{7,6},{6,4},
    {0,4},{1,5},{2,6},{3,7}
};
static constexpr int kCornerOffsets[8][3] = {
    {0,0,0},{1,0,0},{0,1,0},{1,1,0},
    {0,0,1},{1,0,1},{0,1,1},{1,1,1}
};

static void computeVertexNormals(MeshData& mesh) {
    for (auto& v : mesh.vertices) { v.nx = 0; v.ny = 0; v.nz = 0; }
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        auto& v0 = mesh.vertices[mesh.indices[i]];
        auto& v1 = mesh.vertices[mesh.indices[i + 1]];
        auto& v2 = mesh.vertices[mesh.indices[i + 2]];
        Vec3 e1{v1.px - v0.px, v1.py - v0.py, v1.pz - v0.pz};
        Vec3 e2{v2.px - v0.px, v2.py - v0.py, v2.pz - v0.pz};
        Vec3 fn = cross(e1, e2);
        v0.nx += fn.x; v0.ny += fn.y; v0.nz += fn.z;
        v1.nx += fn.x; v1.ny += fn.y; v1.nz += fn.z;
        v2.nx += fn.x; v2.ny += fn.y; v2.nz += fn.z;
    }
    for (auto& v : mesh.vertices) {
        Vec3 n = normalize({v.nx, v.ny, v.nz});
        v.nx = n.x; v.ny = n.y; v.nz = n.z;
    }
}

MeshData TerrainMesher::buildSurfaceNetsChunk(
    const WorldGenerator& gen,
    float originX, float originY, float originZ,
    float cellSize,
    bool includeCaves
) {
    MeshData mesh;
    constexpr int N = CHUNK_CELLS;
    constexpr int G = N + 2;
    constexpr int C = N + 1;

    std::array<MacroSample, G * G> macroGrid{};
    float maxSurface = -1e9f;
    float minSurface =  1e9f;

    for (int z = 0; z < G; ++z) {
        float wz = originZ + z * cellSize;
        for (int x = 0; x < G; ++x) {
            float wx = originX + x * cellSize;
            MacroSample ms = gen.sampleMacro(wx, wz);
            macroGrid[z * G + x] = ms;
            maxSurface = std::max(maxSurface, ms.surfaceHeight);
            minSurface = std::min(minSurface, ms.surfaceHeight);
        }
    }

    float chunkMaxY = originY + (G - 1) * cellSize;
    if (originY > maxSurface + 70.0f) {
        return mesh;
    }
    if (!includeCaves && chunkMaxY < minSurface - 70.0f) {
        return mesh;
    }

    std::vector<float> density(G * G * G);
    bool hasAir = false, hasSolid = false;

    auto dIdx = [](int x, int y, int z) { return (z * G + y) * G + x; };

    for (int z = 0; z < G; ++z) {
        float wz = originZ + z * cellSize;
        for (int x = 0; x < G; ++x) {
            float wx = originX + x * cellSize;
            const MacroSample& ms = macroGrid[z * G + x];
            for (int y = 0; y < G; ++y) {
                float wy = originY + y * cellSize;
                float d = gen.sampleDensity(wx, wy, wz, ms, includeCaves);
                density[dIdx(x, y, z)] = d;
                if (d >= 0.0f) hasSolid = true;
                else hasAir = true;
            }
        }
    }

    if (!hasAir || !hasSolid) {
        return mesh;
    }

    std::vector<int32_t> cellVert(C * C * C, -1);
    auto cIdx = [](int x, int y, int z) { return (z * C + y) * C + x; };

    mesh.minX = mesh.minY = mesh.minZ =  1e9f;
    mesh.maxX = mesh.maxY = mesh.maxZ = -1e9f;

    for (int z = 0; z < C; ++z) {
        for (int y = 0; y < C; ++y) {
            for (int x = 0; x < C; ++x) {
                float vals[8];
                uint8_t mask = 0;
                for (int i = 0; i < 8; ++i) {
                    vals[i] = density[dIdx(
                        x + kCornerOffsets[i][0],
                        y + kCornerOffsets[i][1],
                        z + kCornerOffsets[i][2]
                    )];
                    if (vals[i] >= 0.0f) mask |= (1u << i);
                }
                if (mask == 0 || mask == 255) continue;

                float sumX = 0, sumY = 0, sumZ = 0;
                int crossings = 0;
                for (int e = 0; e < 12; ++e) {
                    int a = kCubeEdges[e][0];
                    int b = kCubeEdges[e][1];
                    if ((vals[a] >= 0.0f) == (vals[b] >= 0.0f)) continue;
                    float t = vals[a] / (vals[a] - vals[b]);
                    sumX += lerpf((float)kCornerOffsets[a][0], (float)kCornerOffsets[b][0], t);
                    sumY += lerpf((float)kCornerOffsets[a][1], (float)kCornerOffsets[b][1], t);
                    sumZ += lerpf((float)kCornerOffsets[a][2], (float)kCornerOffsets[b][2], t);
                    ++crossings;
                }

                float inv = 1.0f / static_cast<float>(crossings);
                float vx = originX + (x + sumX * inv) * cellSize;
                float vy = originY + (y + sumY * inv) * cellSize;
                float vz = originZ + (z + sumZ * inv) * cellSize;

                // Cheap baked 3D neighborhood ambient occlusion directly from density grid
                int solidNeighbors = 0;
                int totalNeighbors = 0;
                for (int dz = -1; dz <= 1; ++dz) {
                    int nz = clampf((float)(z + dz), 0.0f, (float)(G - 1));
                    for (int dy = 0; dy <= 1; ++dy) { // Upper hemisphere occlusion
                        int ny = clampf((float)(y + dy), 0.0f, (float)(G - 1));
                        for (int dx = -1; dx <= 1; ++dx) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            int nx = clampf((float)(x + dx), 0.0f, (float)(G - 1));
                            if (density[dIdx(nx, ny, nz)] >= 0.0f) ++solidNeighbors;
                            ++totalNeighbors;
                        }
                    }
                }
                float occ = static_cast<float>(solidNeighbors) / static_cast<float>(totalNeighbors);
                float ao = clampf(1.15f - occ * 1.15f, 0.20f, 1.0f);

                // Darken deep subterranean caverns slightly for natural depth without raycasting
                float surfY = macroGrid[z * G + x].surfaceHeight;
                if (vy < surfY - 12.0f) {
                    ao *= 0.65f;
                }

                cellVert[cIdx(x, y, z)] = static_cast<int32_t>(mesh.vertices.size());
                mesh.vertices.push_back({vx, vy, vz, 0, 1, 0, ao});

                mesh.minX = std::min(mesh.minX, vx); mesh.maxX = std::max(mesh.maxX, vx);
                mesh.minY = std::min(mesh.minY, vy); mesh.maxY = std::max(mesh.maxY, vy);
                mesh.minZ = std::min(mesh.minZ, vz); mesh.maxZ = std::max(mesh.maxZ, vz);
            }
        }
    }

    auto emitQuad = [&](int32_t v0, int32_t v1, int32_t v2, int32_t v3, bool flip) {
        if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) return;
        if (!flip) {
            mesh.indices.push_back(v0); mesh.indices.push_back(v1); mesh.indices.push_back(v2);
            mesh.indices.push_back(v0); mesh.indices.push_back(v2); mesh.indices.push_back(v3);
        } else {
            mesh.indices.push_back(v0); mesh.indices.push_back(v2); mesh.indices.push_back(v1);
            mesh.indices.push_back(v0); mesh.indices.push_back(v3); mesh.indices.push_back(v2);
        }
    };

    for (int z = 0; z < N; ++z) {
        for (int y = 0; y < N; ++y) {
            for (int x = 0; x < N; ++x) {
                int gx = x + 1, gy = y + 1, gz = z + 1;
                bool s0 = density[dIdx(gx, gy, gz)] >= 0.0f;

                if (gx < N + 1) {
                    bool sx = density[dIdx(gx + 1, gy, gz)] >= 0.0f;
                    if (s0 != sx) {
                        emitQuad(
                            cellVert[cIdx(gx, gy - 1, gz - 1)],
                            cellVert[cIdx(gx, gy,     gz - 1)],
                            cellVert[cIdx(gx, gy,     gz    )],
                            cellVert[cIdx(gx, gy - 1, gz    )],
                            !s0
                        );
                    }
                }
                if (gy < N + 1) {
                    bool sy = density[dIdx(gx, gy + 1, gz)] >= 0.0f;
                    if (s0 != sy) {
                        emitQuad(
                            cellVert[cIdx(gx - 1, gy, gz - 1)],
                            cellVert[cIdx(gx - 1, gy, gz    )],
                            cellVert[cIdx(gx,     gy, gz    )],
                            cellVert[cIdx(gx,     gy, gz - 1)],
                            !s0
                        );
                    }
                }
                if (gz < N + 1) {
                    bool sz = density[dIdx(gx, gy, gz + 1)] >= 0.0f;
                    if (s0 != sz) {
                        emitQuad(
                            cellVert[cIdx(gx - 1, gy - 1, gz)],
                            cellVert[cIdx(gx,     gy - 1, gz)],
                            cellVert[cIdx(gx,     gy,     gz)],
                            cellVert[cIdx(gx - 1, gy,     gz)],
                            !s0
                        );
                    }
                }
            }
        }
    }

    if (!mesh.indices.empty()) {
        computeVertexNormals(mesh);
    }
    return mesh;
}

MeshData TerrainMesher::buildFarLodChunk(
    const WorldGenerator& gen,
    float originX, float originZ,
    float cellSize
) {
    MeshData mesh;
    constexpr int N = CHUNK_CELLS;
    constexpr int V = N + 1;
    mesh.vertices.reserve(V * V + 4 * V);
    mesh.indices.reserve(N * N * 6 + 4 * N * 6);

    mesh.minX = originX;
    mesh.maxX = originX + N * cellSize;
    mesh.minZ = originZ;
    mesh.maxZ = originZ + N * cellSize;
    mesh.minY =  1e9f;
    mesh.maxY = -1e9f;

    std::array<float, V * V> heights{};
    for (int z = 0; z < V; ++z) {
        float wz = originZ + z * cellSize;
        for (int x = 0; x < V; ++x) {
            float wx = originX + x * cellSize;
            float wy = gen.sampleMacro(wx, wz).surfaceHeight;
            heights[z * V + x] = wy;
            mesh.vertices.push_back({wx, wy, wz, 0, 1, 0, 1.0f});
            mesh.minY = std::min(mesh.minY, wy);
            mesh.maxY = std::max(mesh.maxY, wy);
        }
    }

    // Cheap concavity-based vertex ambient occlusion for valleys, canyons & gorges
    for (int z = 0; z < V; ++z) {
        for (int x = 0; x < V; ++x) {
            float h = heights[z * V + x];
            float avgNeighbor = 0.0f;
            int count = 0;
            for (int dz = -1; dz <= 1; ++dz) {
                int nz = std::max(0, std::min(V - 1, z + dz));
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dz == 0) continue;
                    int nx = std::max(0, std::min(V - 1, x + dx));
                    avgNeighbor += heights[nz * V + nx];
                    ++count;
                }
            }
            avgNeighbor /= static_cast<float>(count);
            float concavity = std::max(0.0f, (avgNeighbor - h) / (cellSize * 0.85f));
            mesh.vertices[z * V + x].ao = clampf(1.0f - concavity * 0.45f, 0.35f, 1.0f);
        }
    }

    for (int z = 0; z < N; ++z) {
        for (int x = 0; x < N; ++x) {
            uint32_t i0 = z * V + x;
            uint32_t i1 = i0 + 1;
            uint32_t i2 = i0 + V;
            uint32_t i3 = i2 + 1;
            mesh.indices.push_back(i0); mesh.indices.push_back(i2); mesh.indices.push_back(i1);
            mesh.indices.push_back(i1); mesh.indices.push_back(i2); mesh.indices.push_back(i3);
        }
    }

    computeVertexNormals(mesh);

    float skirtDrop = cellSize * 2.2f;
    auto addSkirtEdge = [&](auto getBorderIdx) {
        uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
        for (int i = 0; i < V; ++i) {
            Vertex v = mesh.vertices[getBorderIdx(i)];
            v.py = std::max(0.0f, v.py - skirtDrop);
            mesh.minY = std::min(mesh.minY, v.py);
            mesh.vertices.push_back(v);
        }
        for (int i = 0; i < N; ++i) {
            uint32_t t0 = getBorderIdx(i);
            uint32_t t1 = getBorderIdx(i + 1);
            uint32_t b0 = base + i;
            uint32_t b1 = base + i + 1;
            mesh.indices.push_back(t0); mesh.indices.push_back(b0); mesh.indices.push_back(t1);
            mesh.indices.push_back(t1); mesh.indices.push_back(b0); mesh.indices.push_back(b1);
        }
    };

    addSkirtEdge([](int i) { return i; });
    addSkirtEdge([](int i) { return N * V + (N - i); });
    addSkirtEdge([](int i) { return (N - i) * V; });
    addSkirtEdge([](int i) { return i * V + N; });

    return mesh;
}

} // namespace terrain
