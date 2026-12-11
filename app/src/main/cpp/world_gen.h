#pragma once
#include "noise.h"

namespace terrain {

struct MacroSample {
    float surfaceHeight;
    float continentalness;
    float erosion;
    float riverFactor;
    float overhangStrength;
};

class WorldGenerator {
public:
    static constexpr float MIN_GROUND_Y = 0.0f;
    static constexpr float MAX_TERRAIN_Y = 1000.0f;

    explicit WorldGenerator(uint32_t seed = 202604);

    MacroSample sampleMacro(float x, float z) const;
    float sampleDensity(float x, float y, float z, const MacroSample& macro, bool includeCaves) const;

private:
    SimplexNoise continentalNoise_;
    SimplexNoise continentalWarp_;
    SimplexNoise erosionNoise_;
    SimplexNoise ridgePrimary_;
    SimplexNoise ridgeSecondary_;
    SimplexNoise detailNoise_;
    SimplexNoise density3DWarp_;

    SimplexNoise riverTrunk_;
    SimplexNoise riverTributary_;
    SimplexNoise riverWarpA_;
    SimplexNoise riverWarpB_;
    SimplexNoise riverWidth_;
    SimplexNoise riverElevation_;

    SimplexNoise canyonFracture_;
    SimplexNoise cavernNoise_;
    SimplexNoise tunnelNoiseA_;
    SimplexNoise tunnelNoiseB_;
    SimplexNoise underRiverPath_;
    SimplexNoise underRiverWarp_;
    SimplexNoise underRiverDepth_;

    float evalRiverSystem(float x, float z, float rawTerrainHeight, float& outRiverFactor) const;
    float evalUndergroundCarving(float x, float y, float z, float surfaceY) const;
};

} // namespace terrain
