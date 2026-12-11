#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <array>

namespace terrain {

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
};

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 normalize(const Vec3& v) {
    float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    return len > 1e-6f ? Vec3{v.x / len, v.y / len, v.z / len} : Vec3{0, 1, 0};
}

inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}
inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}
inline float smoothstep(float edge0, float edge1, float x) {
    float t = clampf((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

struct SplinePoint {
    float x;
    float y;
};

template <size_t N>
inline float evalSpline(float x, const std::array<SplinePoint, N>& pts) {
    if (x <= pts[0].x) return pts[0].y;
    if (x >= pts[N - 1].x) return pts[N - 1].y;
    for (size_t i = 0; i < N - 1; ++i) {
        if (x <= pts[i + 1].x) {
            float t = (x - pts[i].x) / (pts[i + 1].x - pts[i].x);
            t = t * t * (3.0f - 2.0f * t);
            return lerpf(pts[i].y, pts[i + 1].y, t);
        }
    }
    return pts[N - 1].y;
}

class SimplexNoise {
public:
    explicit SimplexNoise(uint32_t seed = 1337) {
        std::array<uint8_t, 256> p;
        for (int i = 0; i < 256; ++i) p[i] = static_cast<uint8_t>(i);
        uint32_t s = seed;
        for (int i = 255; i > 0; --i) {
            s = s * 1664525u + 1013904223u;
            int j = static_cast<int>((s >> 16) % (i + 1));
            std::swap(p[i], p[j]);
        }
        for (int i = 0; i < 512; ++i) perm_[i] = p[i & 255];
    }

    float noise2D(float x, float y) const {
        constexpr float F2 = 0.366025403f;
        constexpr float G2 = 0.211324865f;

        float s = (x + y) * F2;
        int i = fastFloor(x + s);
        int j = fastFloor(y + s);
        float t = (i + j) * G2;
        float x0 = x - (i - t);
        float y0 = y - (j - t);

        int i1 = (x0 > y0) ? 1 : 0;
        int j1 = (x0 > y0) ? 0 : 1;

        float x1 = x0 - i1 + G2;
        float y1 = y0 - j1 + G2;
        float x2 = x0 - 1.0f + 2.0f * G2;
        float y2 = y0 - 1.0f + 2.0f * G2;

        int ii = i & 255;
        int jj = j & 255;

        float n0 = 0.0f, n1 = 0.0f, n2 = 0.0f;
        float t0 = 0.5f - x0 * x0 - y0 * y0;
        if (t0 >= 0.0f) {
            t0 *= t0;
            n0 = t0 * t0 * grad2(perm_[ii + perm_[jj]], x0, y0);
        }
        float t1 = 0.5f - x1 * x1 - y1 * y1;
        if (t1 >= 0.0f) {
            t1 *= t1;
            n1 = t1 * t1 * grad2(perm_[ii + i1 + perm_[jj + j1]], x1, y1);
        }
        float t2 = 0.5f - x2 * x2 - y2 * y2;
        if (t2 >= 0.0f) {
            t2 *= t2;
            n2 = t2 * t2 * grad2(perm_[ii + 1 + perm_[jj + 1]], x2, y2);
        }
        return 70.0f * (n0 + n1 + n2);
    }

    float noise3D(float x, float y, float z) const {
        constexpr float F3 = 1.0f / 3.0f;
        constexpr float G3 = 1.0f / 6.0f;

        float s = (x + y + z) * F3;
        int i = fastFloor(x + s);
        int j = fastFloor(y + s);
        int k = fastFloor(z + s);
        float t = (i + j + k) * G3;
        float x0 = x - (i - t);
        float y0 = y - (j - t);
        float z0 = z - (k - t);

        int i1, j1, k1, i2, j2, k2;
        if (x0 >= y0) {
            if (y0 >= z0) { i1=1; j1=0; k1=0; i2=1; j2=1; k2=0; }
            else if (x0 >= z0) { i1=1; j1=0; k1=0; i2=1; j2=0; k2=1; }
            else { i1=0; j1=0; k1=1; i2=1; j2=0; k2=1; }
        } else {
            if (y0 < z0) { i1=0; j1=0; k1=1; i2=0; j2=1; k2=1; }
            else if (x0 < z0) { i1=0; j1=1; k1=0; i2=0; j2=1; k2=1; }
            else { i1=0; j1=1; k1=0; i2=1; j2=1; k2=0; }
        }

        float x1 = x0 - i1 + G3, y1 = y0 - j1 + G3, z1 = z0 - k1 + G3;
        float x2 = x0 - i2 + 2.0f * G3, y2 = y0 - j2 + 2.0f * G3, z2 = z0 - k2 + 2.0f * G3;
        float x3 = x0 - 1.0f + 3.0f * G3, y3 = y0 - 1.0f + 3.0f * G3, z3 = z0 - 1.0f + 3.0f * G3;

        int ii = i & 255, jj = j & 255, kk = k & 255;

        float n0 = 0, n1 = 0, n2 = 0, n3 = 0;
        float t0 = 0.6f - x0*x0 - y0*y0 - z0*z0;
        if (t0 > 0) { t0 *= t0; n0 = t0 * t0 * grad3(perm_[ii + perm_[jj + perm_[kk]]], x0, y0, z0); }
        float t1 = 0.6f - x1*x1 - y1*y1 - z1*z1;
        if (t1 > 0) { t1 *= t1; n1 = t1 * t1 * grad3(perm_[ii+i1 + perm_[jj+j1 + perm_[kk+k1]]], x1, y1, z1); }
        float t2 = 0.6f - x2*x2 - y2*y2 - z2*z2;
        if (t2 > 0) { t2 *= t2; n2 = t2 * t2 * grad3(perm_[ii+i2 + perm_[jj+j2 + perm_[kk+k2]]], x2, y2, z2); }
        float t3 = 0.6f - x3*x3 - y3*y3 - z3*z3;
        if (t3 > 0) { t3 *= t3; n3 = t3 * t3 * grad3(perm_[ii+1 + perm_[jj+1 + perm_[kk+1]]], x3, y3, z3); }

        return 32.0f * (n0 + n1 + n2 + n3);
    }

    float fbm2D(float x, float z, int octaves, float lacunarity = 2.05f, float gain = 0.5f) const {
        float sum = 0.0f, amp = 1.0f, freq = 1.0f, norm = 0.0f;
        for (int i = 0; i < octaves; ++i) {
            sum += noise2D(x * freq, z * freq) * amp;
            norm += amp;
            freq *= lacunarity;
            amp *= gain;
        }
        return sum / norm;
    }

    float ridged2D(float x, float z, int octaves, float lacunarity = 2.12f, float gain = 0.52f) const {
        float sum = 0.0f, amp = 0.5f, freq = 1.0f, weight = 1.0f, norm = 0.0f;
        for (int i = 0; i < octaves; ++i) {
            float n = 1.0f - std::fabs(noise2D(x * freq, z * freq));
            n = n * n * weight;
            weight = clampf(n * 1.9f, 0.0f, 1.0f);
            sum += n * amp;
            norm += amp;
            freq *= lacunarity;
            amp *= gain;
        }
        return sum / norm;
    }

    float fbm3D(float x, float y, float z, int octaves) const {
        float sum = 0.0f, amp = 1.0f, freq = 1.0f, norm = 0.0f;
        for (int i = 0; i < octaves; ++i) {
            sum += noise3D(x * freq, y * freq, z * freq) * amp;
            norm += amp;
            freq *= 2.03f;
            amp *= 0.5f;
        }
        return sum / norm;
    }

private:
    std::array<uint8_t, 512> perm_{};

    static inline int fastFloor(float x) {
        int xi = static_cast<int>(x);
        return x < xi ? xi - 1 : xi;
    }

    static inline float grad2(uint8_t hash, float x, float y) {
        static constexpr float g[8][2] = {
            {1,1}, {-1,1}, {1,-1}, {-1,-1},
            {1,0}, {-1,0}, {0,1},  {0,-1}
        };
        const auto& v = g[hash & 7];
        return v[0] * x + v[1] * y;
    }

    static inline float grad3(uint8_t hash, float x, float y, float z) {
        static constexpr float g[12][3] = {
            {1,1,0},{-1,1,0},{1,-1,0},{-1,-1,0},
            {1,0,1},{-1,0,1},{1,0,-1},{-1,0,-1},
            {0,1,1},{0,-1,1},{0,1,-1},{0,-1,-1}
        };
        const auto& v = g[hash % 12];
        return v[0] * x + v[1] * y + v[2] * z;
    }
};

} // namespace terrain
