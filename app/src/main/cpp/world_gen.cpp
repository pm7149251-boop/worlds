#include "world_gen.h"

namespace terrain {

WorldGenerator::WorldGenerator(uint32_t seed)
    : continentalNoise_(seed + 11),
      continentalWarp_(seed + 23),
      erosionNoise_(seed + 37),
      ridgePrimary_(seed + 53),
      ridgeSecondary_(seed + 71),
      detailNoise_(seed + 89),
      density3DWarp_(seed + 107),
      riverTrunk_(seed + 9001),
      riverTributary_(seed + 9043),
      riverWarpA_(seed + 9091),
      riverWarpB_(seed + 9137),
      riverWidth_(seed + 9181),
      riverElevation_(seed + 9227),
      canyonFracture_(seed + 17011),
      cavernNoise_(seed + 17053),
      tunnelNoiseA_(seed + 17107),
      tunnelNoiseB_(seed + 17159),
      underRiverPath_(seed + 24001),
      underRiverWarp_(seed + 24049),
      underRiverDepth_(seed + 24097) {}

float WorldGenerator::evalRiverSystem(float x, float z, float rawTerrainHeight, float& outRiverFactor) const {
    constexpr float warpScale1 = 1.0f / 2600.0f;
    float wx1 = riverWarpA_.fbm2D(x * warpScale1, z * warpScale1, 3) * 850.0f;
    float wz1 = riverWarpB_.fbm2D((x + 4100.0f) * warpScale1, (z - 2900.0f) * warpScale1, 3) * 850.0f;

    constexpr float warpScale2 = 1.0f / 650.0f;
    float wx2 = riverWarpA_.noise2D((x + wx1) * warpScale2, (z + wz1) * warpScale2) * 140.0f;
    float wz2 = riverWarpB_.noise2D((x + wx1 - 1200.0f) * warpScale2, (z + wz1 + 1700.0f) * warpScale2) * 140.0f;

    float rx = x + wx1 + wx2;
    float rz = z + wz1 + wz2;

    float trunkDist = std::fabs(riverTrunk_.noise2D(rx / 4200.0f, rz / 4200.0f));
    float tribDist = std::fabs(riverTributary_.noise2D((rx + 7300.0f) / 1650.0f, (rz - 5100.0f) / 1650.0f));

    float widthMod = 0.65f + 0.70f * (0.5f + 0.5f * riverWidth_.noise2D(x / 1800.0f, z / 1800.0f));
    float trunkHalfWidth = 0.032f * widthMod;
    float tribHalfWidth  = 0.018f * widthMod;

    float trunkMask = 1.0f - smoothstep(0.0f, trunkHalfWidth, trunkDist);
    float tribMask  = 1.0f - smoothstep(0.0f, tribHalfWidth, tribDist);
    tribMask *= smoothstep(820.0f, 450.0f, rawTerrainHeight);

    float riverMask = std::max(trunkMask, tribMask * 0.72f);

    float valleyZone = std::max(
        1.0f - smoothstep(0.0f, trunkHalfWidth * 3.8f, trunkDist),
        (1.0f - smoothstep(0.0f, tribHalfWidth * 2.8f, tribDist)) * 0.55f
    );

    outRiverFactor = riverMask;

    if (valleyZone <= 0.0001f) {
        return rawTerrainHeight;
    }

    float regionalSlope = 0.5f + 0.5f * riverElevation_.fbm2D(x / 6500.0f, z / 6500.0f, 2);
    float riverbedY = 32.0f + regionalSlope * 95.0f;

    float heightAboveBed = std::max(0.0f, rawTerrainHeight - riverbedY);
    float canyonSharpness = smoothstep(180.0f, 520.0f, rawTerrainHeight);

    float wallProfile = std::pow(valleyZone, lerpf(1.6f, 0.78f, canyonSharpness));
    float terraceSteps = std::sin(wallProfile * 18.8495f) * 0.025f * canyonSharpness;
    float carveBlend = clampf(std::max(riverMask, wallProfile + terraceSteps), 0.0f, 1.0f);

    float carvedHeight = rawTerrainHeight - heightAboveBed * carveBlend;
    if (riverMask > 0.75f) {
        float innerT = smoothstep(0.75f, 0.96f, riverMask);
        carvedHeight = lerpf(carvedHeight, riverbedY, innerT);
    }
    return std::max(28.0f, carvedHeight);
}

MacroSample WorldGenerator::sampleMacro(float x, float z) const {
    float cWarpX = continentalWarp_.fbm2D(x / 3200.0f, z / 3200.0f, 2) * 900.0f;
    float cWarpZ = continentalWarp_.fbm2D((x + 5200.0f) / 3200.0f, (z - 3100.0f) / 3200.0f, 2) * 900.0f;
    float C = continentalNoise_.fbm2D((x + cWarpX) / 4800.0f, (z + cWarpZ) / 4800.0f, 4);

    static constexpr std::array<SplinePoint, 6> kContinentalSpline = {{
        {-1.00f, 125.0f},
        {-0.45f, 185.0f},
        {-0.05f, 320.0f},
        { 0.30f, 520.0f},
        { 0.65f, 710.0f},
        { 1.00f, 835.0f}
    }};
    float baseElevation = evalSpline(C, kContinentalSpline);

    float E = 0.5f + 0.5f * erosionNoise_.fbm2D(x / 2300.0f, z / 2300.0f, 4);
    E = clampf(E, 0.0f, 1.0f);
    float sharpness = 1.0f - smoothstep(0.12f, 0.85f, E);

    float ridgeWarpX = detailNoise_.noise2D(x / 900.0f, z / 900.0f) * 220.0f;
    float ridgeWarpZ = detailNoise_.noise2D((x - 1900.0f) / 900.0f, (z + 2300.0f) / 900.0f) * 220.0f;

    float majorRidge = ridgePrimary_.ridged2D((x + ridgeWarpX) / 1350.0f, (z + ridgeWarpZ) / 1350.0f, 5);
    float spurRidge  = ridgeSecondary_.ridged2D(x / 420.0f, z / 420.0f, 4);

    float mountainRelief = (std::pow(majorRidge, 1.45f) * 340.0f + spurRidge * 95.0f) * (0.22f + 0.92f * sharpness);

    float alpineBoost = smoothstep(-0.35f, 0.55f, C);
    float rawHeight = baseElevation + mountainRelief * (0.28f + 0.82f * alpineBoost);

    float micro = detailNoise_.fbm2D(x / 110.0f, z / 110.0f, 3) * (8.0f + 22.0f * sharpness);
    rawHeight += micro;

    float frac = std::fabs(canyonFracture_.noise2D((x + ridgeWarpX * 0.5f) / 1950.0f, (z + ridgeWarpZ * 0.5f) / 1950.0f));
    float canyonMask = 1.0f - smoothstep(0.0f, 0.020f, frac);
    float canyonEnable = smoothstep(260.0f, 520.0f, rawHeight) * (1.0f - 0.5f * E);
    rawHeight -= canyonMask * canyonEnable * 210.0f;

    float riverFactor = 0.0f;
    float finalHeight = evalRiverSystem(x, z, rawHeight, riverFactor);

    finalHeight = clampf(finalHeight, 12.0f, MAX_TERRAIN_Y);

    return MacroSample{
        finalHeight,
        C,
        E,
        riverFactor,
        sharpness * (0.35f + 0.65f * alpineBoost)
    };
}

float WorldGenerator::evalUndergroundCarving(float x, float y, float z, float surfaceY) const {
    if (y < 6.0f || y > surfaceY + 8.0f) {
        return 0.0f;
    }

    float carve = 0.0f;
    float floorGuard = smoothstep(6.0f, 20.0f, y);

    if (y < 420.0f && y < surfaceY - 18.0f) {
        float cVal = cavernNoise_.fbm3D(x / 145.0f, y / 75.0f, z / 145.0f, 3);
        float cavernOpen = smoothstep(0.42f, 0.68f, cVal);
        carve = std::max(carve, cavernOpen * 45.0f * floorGuard);
    }

    if (y < 520.0f) {
        float n1 = tunnelNoiseA_.fbm3D(x / 110.0f, y / 85.0f, z / 110.0f, 2);
        float n2 = tunnelNoiseB_.fbm3D((x + 3100.0f) / 110.0f, y / 85.0f, (z - 2700.0f) / 110.0f, 2);
        float tubeDistSq = n1 * n1 + n2 * n2;
        float tubeMask = 1.0f - smoothstep(0.008f, 0.032f, tubeDistSq);
        carve = std::max(carve, tubeMask * 38.0f * floorGuard);
    }

    if (y >= 12.0f && y <= 175.0f) {
        float uwx = underRiverWarp_.fbm2D(x / 950.0f, z / 950.0f, 2) * 280.0f;
        float uwz = underRiverWarp_.fbm2D((x - 4200.0f) / 950.0f, (z + 3600.0f) / 950.0f, 2) * 280.0f;
        float urDist = std::fabs(underRiverPath_.noise2D((x + uwx) / 1250.0f, (z + uwz) / 1250.0f));

        float urHoriz = 1.0f - smoothstep(0.0f, 0.038f, urDist);
        if (urHoriz > 0.001f) {
            float bedY = 24.0f + 95.0f * (0.5f + 0.5f * underRiverDepth_.fbm2D(x / 1800.0f, z / 1800.0f, 2));
            float archHeight = 14.0f + 22.0f * urHoriz;
            float relY = y - bedY;
            if (relY > -2.0f && relY < archHeight) {
                float flatFloor = smoothstep(-2.0f, 1.5f, relY);
                float vaultedRoof = 1.0f - smoothstep(archHeight * 0.55f, archHeight, relY);
                carve = std::max(carve, urHoriz * flatFloor * vaultedRoof * 52.0f * floorGuard);
            }
        }
    }

    return carve;
}

float WorldGenerator::sampleDensity(float x, float y, float z, const MacroSample& macro, bool includeCaves) const {
    if (y <= MIN_GROUND_Y) return 100.0f;
    if (y >= MAX_TERRAIN_Y + 8.0f) return -100.0f;

    float density = macro.surfaceHeight - y;

    if (std::fabs(density) < 75.0f && macro.overhangStrength > 0.05f) {
        float warp3D = density3DWarp_.fbm3D(x / 95.0f, y / 65.0f, z / 95.0f, 3);
        float overhangAmp = (18.0f + 34.0f * macro.overhangStrength) * (1.0f - macro.riverFactor);
        density += warp3D * overhangAmp;
    }

    if (includeCaves && density > -15.0f) {
        float carve = evalUndergroundCarving(x, y, z, macro.surfaceHeight);
        density -= carve;
    }

    if (y < 4.0f) {
        density = std::max(density, (4.0f - y) * 25.0f);
    }

    return density;
}

} // namespace terrain
