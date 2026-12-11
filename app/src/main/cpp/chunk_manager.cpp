#include "chunk_manager.h"
#include <cmath>

namespace terrain {

float ChunkManager::cellSizeForLod(uint8_t lod) {
    static constexpr float kSizes[6] = {2.0f, 4.0f, 10.0f, 22.0f, 48.0f, 96.0f};
    return kSizes[lod < 6 ? lod : 5];
}

ChunkManager::ChunkManager(uint32_t seed) : gen_(seed) {
    unsigned int numThreads = std::max(2u, std::min(4u, std::thread::hardware_concurrency()));
    for (unsigned int i = 0; i < numThreads; ++i) {
        workers_.emplace_back(&ChunkManager::workerLoop, this);
    }
}

ChunkManager::~ChunkManager() {
    running_ = false;
    queueCv_.notify_all();
    for (auto& t : workers_) {
        if (t.joinable()) t.join();
    }
    clearGpuResources();
}

void ChunkManager::clearGpuResources() {
    for (auto& [k, c] : loaded_) {
        if (c.vao) glDeleteVertexArrays(1, &c.vao);
        if (c.vbo) glDeleteBuffers(1, &c.vbo);
        if (c.ebo) glDeleteBuffers(1, &c.ebo);
    }
    loaded_.clear();
}

void ChunkManager::workerLoop() {
    while (running_) {
        ChunkKey key{};
        {
            std::unique_lock<std::mutex> lock(queueMutex_);
            queueCv_.wait(lock, [&] { return !running_ || !workQueue_.empty(); });
            if (!running_) break;
            key = workQueue_.front();
            workQueue_.pop();
        }

        float cell = cellSizeForLod(key.lod);
        float span = cell * TerrainMesher::CHUNK_CELLS;
        float ox = key.cx * span;
        float oy = key.cy * span;
        float oz = key.cz * span;

        MeshData mesh;
        bool isSub = false;

        if (key.lod <= 1) {
            mesh = TerrainMesher::buildSurfaceNetsChunk(gen_, ox, oy, oz, cell, true);
            float centerSurface = gen_.sampleMacro(ox + span * 0.5f, oz + span * 0.5f).surfaceHeight;
            isSub = (oy + span < centerSurface - 24.0f);
        } else {
            mesh = TerrainMesher::buildFarLodChunk(gen_, ox, oz, cell);
        }

        std::lock_guard<std::mutex> lock(queueMutex_);
        readyQueue_.push({key, std::move(mesh), isSub});
    }
}

void ChunkManager::update(const Vec3& camPos, int maxUploadsPerFrame) {
    int uploads = 0;
    while (uploads < maxUploadsPerFrame) {
        ReadyChunk item;
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (readyQueue_.empty()) break;
            item = std::move(readyQueue_.front());
            readyQueue_.pop();
        }
        pending_.erase(item.key);

        GpuChunk gpu;
        gpu.lod = item.key.lod;
        gpu.isSubterranean = item.isSubterranean;
        gpu.minX = item.mesh.minX; gpu.maxX = item.mesh.maxX;
        gpu.minY = item.mesh.minY; gpu.maxY = item.mesh.maxY;
        gpu.minZ = item.mesh.minZ; gpu.maxZ = item.mesh.maxZ;

        if (!item.mesh.empty()) {
            glGenVertexArrays(1, &gpu.vao);
            glGenBuffers(1, &gpu.vbo);
            glGenBuffers(1, &gpu.ebo);

            glBindVertexArray(gpu.vao);
            glBindBuffer(GL_ARRAY_BUFFER, gpu.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         item.mesh.vertices.size() * sizeof(Vertex),
                         item.mesh.vertices.data(), GL_STATIC_DRAW);

            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gpu.ebo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         item.mesh.indices.size() * sizeof(uint32_t),
                         item.mesh.indices.data(), GL_STATIC_DRAW);

            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)0);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)(3 * sizeof(float)));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)(6 * sizeof(float)));
            glBindVertexArray(0);

            gpu.indexCount = static_cast<GLsizei>(item.mesh.indices.size());
            ++uploads;
        }
        loaded_[item.key] = gpu;
    }

    std::unordered_set<ChunkKey, ChunkKeyHash> desired;
    static constexpr int kRingRadii[6] = {4, 4, 4, 4, 4, 4};

    for (uint8_t lod = 0; lod < 6; ++lod) {
        float cell = cellSizeForLod(lod);
        float span = cell * TerrainMesher::CHUNK_CELLS;
        int camCX = static_cast<int>(std::floor(camPos.x / span));
        int camCZ = static_cast<int>(std::floor(camPos.z / span));
        int R = kRingRadii[lod];

        float innerCut = (lod == 0) ? 0.0f : (cellSizeForLod(lod - 1) * TerrainMesher::CHUNK_CELLS * (kRingRadii[lod - 1] - 0.5f));

        for (int dz = -R; dz <= R; ++dz) {
            for (int dx = -R; dx <= R; ++dx) {
                float distX = dx * span;
                float distZ = dz * span;
                float dist = std::sqrt(distX * distX + distZ * distZ);
                if (lod > 0 && dist < innerCut) continue;

                int cx = camCX + dx;
                int cz = camCZ + dz;

                if (lod <= 1) {
                    float wx = (cx + 0.5f) * span;
                    float wz = (cz + 0.5f) * span;
                    float surfY = gen_.sampleMacro(wx, wz).surfaceHeight;
                    int minCY = std::max(0, static_cast<int>(std::floor((std::min(surfY, camPos.y) - 160.0f) / span)));
                    int maxCY = std::min(static_cast<int>(std::ceil(1020.0f / span)),
                                         static_cast<int>(std::ceil((std::max(surfY, camPos.y) + 96.0f) / span)));
                    for (int cy = minCY; cy <= maxCY; ++cy) {
                        desired.insert({cx, cy, cz, lod});
                    }
                } else {
                    desired.insert({cx, 0, cz, lod});
                }
            }
        }
    }

    for (auto it = loaded_.begin(); it != loaded_.end(); ) {
        if (desired.find(it->first) == desired.end()) {
            const auto& c = it->second;
            if (c.vao) glDeleteVertexArrays(1, &c.vao);
            if (c.vbo) glDeleteBuffers(1, &c.vbo);
            if (c.ebo) glDeleteBuffers(1, &c.ebo);
            it = loaded_.erase(it);
        } else {
            ++it;
        }
    }

    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        for (const auto& k : desired) {
            if (loaded_.find(k) == loaded_.end() && pending_.find(k) == pending_.end()) {
                pending_.insert(k);
                workQueue_.push(k);
            }
        }
    }
    queueCv_.notify_all();
}

void ChunkManager::extractFrustumPlanes(const float m[16], FrustumPlane p[6]) {
    p[0] = {m[3] + m[0], m[7] + m[4], m[11] + m[8],  m[15] + m[12]};
    p[1] = {m[3] - m[0], m[7] - m[4], m[11] - m[8],  m[15] - m[12]};
    p[2] = {m[3] + m[1], m[7] + m[5], m[11] + m[9],  m[15] + m[13]};
    p[3] = {m[3] - m[1], m[7] - m[5], m[11] - m[9],  m[15] - m[13]};
    p[4] = {m[3] + m[2], m[7] + m[6], m[11] + m[10], m[15] + m[14]};
    p[5] = {m[3] - m[2], m[7] - m[6], m[11] - m[10], m[15] - m[14]};
    for (int i = 0; i < 6; ++i) {
        float inv = 1.0f / std::sqrt(p[i].a * p[i].a + p[i].b * p[i].b + p[i].c * p[i].c);
        p[i].a *= inv; p[i].b *= inv; p[i].c *= inv; p[i].d *= inv;
    }
}

bool ChunkManager::aabbInFrustum(const FrustumPlane planes[6], const GpuChunk& c) {
    for (int i = 0; i < 6; ++i) {
        float px = (planes[i].a >= 0) ? c.maxX : c.minX;
        float py = (planes[i].b >= 0) ? c.maxY : c.minY;
        float pz = (planes[i].c >= 0) ? c.maxZ : c.minZ;
        if (planes[i].a * px + planes[i].b * py + planes[i].c * pz + planes[i].d < 0.0f) {
            return false;
        }
    }
    return true;
}

void ChunkManager::render(const Vec3& camPos, const float viewProj[16]) {
    FrustumPlane planes[6];
    extractFrustumPlanes(viewProj, planes);

    float camSurfaceY = gen_.sampleMacro(camPos.x, camPos.z).surfaceHeight;
    bool cameraHighAboveGround = (camPos.y > camSurfaceY + 45.0f);

    for (const auto& [key, c] : loaded_) {
        if (c.indexCount == 0) continue;
        if (cameraHighAboveGround && c.isSubterranean) continue;
        if (!aabbInFrustum(planes, c)) continue;

        glBindVertexArray(c.vao);
        glDrawElements(GL_TRIANGLES, c.indexCount, GL_UNSIGNED_INT, nullptr);
    }
    glBindVertexArray(0);
}

} // namespace terrain
