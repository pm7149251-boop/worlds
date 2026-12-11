#pragma once
#include <GLES3/gl3.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <queue>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include "mesher.h"

namespace terrain {

struct ChunkKey {
    int32_t cx, cy, cz;
    uint8_t lod;
    bool operator==(const ChunkKey& o) const {
        return cx == o.cx && cy == o.cy && cz == o.cz && lod == o.lod;
    }
};

struct ChunkKeyHash {
    size_t operator()(const ChunkKey& k) const {
        size_t h = std::hash<int32_t>{}(k.cx);
        h ^= std::hash<int32_t>{}(k.cy) * 0x9e3779b9 + (h << 6) + (h >> 2);
        h ^= std::hash<int32_t>{}(k.cz) * 0x85ebca6b + (h << 6) + (h >> 2);
        h ^= std::hash<uint8_t>{}(k.lod) * 0xc2b2ae35;
        return h;
    }
};

struct FrustumPlane {
    float a, b, c, d;
};

struct GpuChunk {
    GLuint vao = 0, vbo = 0, ebo = 0;
    GLsizei indexCount = 0;
    float minX = 0, minY = 0, minZ = 0;
    float maxX = 0, maxY = 0, maxZ = 0;
    uint8_t lod = 0;
    bool isSubterranean = false;
};

class ChunkManager {
public:
    explicit ChunkManager(uint32_t seed);
    ~ChunkManager();

    void update(const Vec3& camPos, int maxUploadsPerFrame = 8);
    void render(const Vec3& camPos, const float viewProj[16]);
    void clearGpuResources();
    const WorldGenerator& generator() const { return gen_; }

private:
    struct ReadyChunk {
        ChunkKey key;
        MeshData mesh;
        bool isSubterranean = false;
    };

    WorldGenerator gen_;
    std::unordered_map<ChunkKey, GpuChunk, ChunkKeyHash> loaded_;
    std::unordered_set<ChunkKey, ChunkKeyHash> pending_;

    std::queue<ChunkKey> workQueue_;
    std::queue<ReadyChunk> readyQueue_;
    std::mutex queueMutex_;
    std::condition_variable queueCv_;
    std::vector<std::thread> workers_;
    std::atomic<bool> running_{true};

    void workerLoop();
    static float cellSizeForLod(uint8_t lod);
    static void extractFrustumPlanes(const float m[16], FrustumPlane planes[6]);
    static bool aabbInFrustum(const FrustumPlane planes[6], const GpuChunk& c);
};

} // namespace terrain
