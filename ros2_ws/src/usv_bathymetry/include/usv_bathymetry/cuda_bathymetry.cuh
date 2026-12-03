#pragma once

#include <cuda_runtime.h>
#include <vector>
#include <cstdint>

namespace usv_bathymetry {
namespace cuda {

struct BeamData {
    float range;
    float angle;
    float intensity;
    float quality;
    int beam_idx;
};

struct MotionData {
    float roll;
    float pitch;
    float heave;
    float heading;
    float roll_rate;
    float pitch_rate;
    float heave_rate;
    float heading_rate;
};

struct SVPProfile {
    float* depths;
    float* velocities;
    int num_samples;
};

struct BathymetricPoint {
    float x;
    float y;
    float z;
    float intensity;
    float quality;
};

struct GridParams {
    float origin_x;
    float origin_y;
    float resolution;
    int width;
    int height;
};

constexpr int MAX_BEAMS = 512;
constexpr int MAX_SVP_SAMPLES = 1000;
constexpr int THREADS_PER_BLOCK = 256;

cudaError_t launch_beam_forming(
    const float* raw_data,
    BeamData* output_beams,
    int num_beams,
    cudaStream_t stream = 0
);

cudaError_t launch_motion_compensation(
    const BeamData* input_beams,
    BeamData* output_beams,
    const MotionData& motion,
    int num_beams,
    cudaStream_t stream = 0
);

cudaError_t launch_svp_correction(
    const BeamData* input_beams,
    BathymetricPoint* output_points,
    const SVPProfile& svp,
    const float* position,
    int num_beams,
    float yaw,
    cudaStream_t stream = 0
);

cudaError_t launch_outlier_filter(
    BathymetricPoint* points,
    bool* valid_mask,
    int num_points,
    float threshold_sigma,
    cudaStream_t stream = 0
);

cudaError_t launch_grid_generation(
    const BathymetricPoint* points,
    const bool* valid_mask,
    float* grid_depths,
    float* grid_quality,
    int* grid_counts,
    const GridParams& params,
    int num_points,
    cudaStream_t stream = 0
);

cudaError_t launch_georeferencing(
    const BathymetricPoint* local_points,
    BathymetricPoint* geo_points,
    const float* position,
    const float* orientation,
    int num_points,
    cudaStream_t stream = 0
);

}
}
