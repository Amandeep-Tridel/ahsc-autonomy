#include "usv_bathymetry/cuda_bathymetry.cuh"
#include <cuda_runtime.h>
#include <cmath>
#include <cstdio>

namespace usv_bathymetry {
namespace cuda {

__global__ void kernel_beam_forming(
    const float* __restrict__ raw_data,
    BeamData* __restrict__ output_beams,
    int num_beams
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_beams) return;
    
    float angle = -60.0f + (120.0f * idx) / (num_beams - 1);
    angle *= M_PI / 180.0f;
    
    float raw_range = raw_data[idx];
    float corrected_range = raw_range * 1.0f;
    
    output_beams[idx].range = corrected_range;
    output_beams[idx].angle = angle;
    output_beams[idx].intensity = raw_data[idx + num_beams];
    output_beams[idx].quality = raw_data[idx + 2 * num_beams];
    output_beams[idx].beam_idx = idx;
}

cudaError_t launch_beam_forming(
    const float* raw_data,
    BeamData* output_beams,
    int num_beams,
    cudaStream_t stream
) {
    int blocks = (num_beams + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    kernel_beam_forming<<<blocks, THREADS_PER_BLOCK, 0, stream>>>(
        raw_data, output_beams, num_beams
    );
    return cudaGetLastError();
}

__device__ float3 rotate_by_motion(
    float x, float y, float z,
    float roll, float pitch, float heading
) {
    float cr = cosf(roll);
    float sr = sinf(roll);
    float cp = cosf(pitch);
    float sp = sinf(pitch);
    float ch = cosf(heading);
    float sh = sinf(heading);
    
    float y1 = y * cr - z * sr;
    float z1 = y * sr + z * cr;
    float x1 = x * cp + z1 * sp;
    float z2 = -x * sp + z1 * cp;
    float x2 = x1 * ch - y1 * sh;
    float y2 = x1 * sh + y1 * ch;
    
    return make_float3(x2, y2, z2);
}

__global__ void kernel_motion_compensation(
    const BeamData* __restrict__ input_beams,
    BeamData* __restrict__ output_beams,
    const MotionData motion,
    int num_beams
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_beams) return;
    
    float range = input_beams[idx].range;
    float angle = input_beams[idx].angle;
    
    float x = range * sinf(angle);
    float z = -range * cosf(angle);
    
    float3 corrected = rotate_by_motion(x, 0.0f, z, motion.roll, motion.pitch, motion.heading);
    
    float corrected_range = sqrtf(corrected.x * corrected.x + corrected.y * corrected.y + corrected.z * corrected.z);
    float corrected_angle = atan2f(corrected.x, -corrected.z);
    
    output_beams[idx].range = corrected_range;
    output_beams[idx].angle = corrected_angle;
    output_beams[idx].intensity = input_beams[idx].intensity;
    output_beams[idx].quality = input_beams[idx].quality;
    output_beams[idx].beam_idx = idx;
}

cudaError_t launch_motion_compensation(
    const BeamData* input_beams,
    BeamData* output_beams,
    const MotionData& motion,
    int num_beams,
    cudaStream_t stream
) {
    int blocks = (num_beams + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    kernel_motion_compensation<<<blocks, THREADS_PER_BLOCK, 0, stream>>>(
        input_beams, output_beams, motion, num_beams
    );
    return cudaGetLastError();
}

__device__ float ray_trace_svp(
    float initial_angle,
    const float* __restrict__ svp_depths,
    const float* __restrict__ svp_velocities,
    int svp_samples,
    float max_range
) {
    if (svp_samples < 2) {
        return max_range;
    }

    float x = 0.0f;
    float z = 0.0f;
    float angle = initial_angle;
    float remaining_range = max_range;
    
    for (int i = 0; i < svp_samples - 1 && remaining_range > 0; i++) {
        float v1 = svp_velocities[i];
        float v2 = svp_velocities[i + 1];
        float layer_depth = svp_depths[i + 1] - svp_depths[i];
        
        float sin_angle1 = sinf(angle);
        float sin_angle2 = sin_angle1 * v2 / v1;
        
        if (fabsf(sin_angle2) > 1.0f) break;
        
        float angle2 = asinf(sin_angle2);
        float avg_angle = (angle + angle2) / 2.0f;
        float layer_range = layer_depth / cosf(avg_angle);
        
        if (layer_range > remaining_range) {
            x += remaining_range * sinf(avg_angle);
            z += remaining_range * cosf(avg_angle);
            break;
        }
        
        x += layer_range * sinf(avg_angle);
        z += layer_depth;
        remaining_range -= layer_range;
        angle = angle2;
    }
    
    return sqrtf(x * x + z * z);
}

__global__ void kernel_svp_correction(
    const BeamData* __restrict__ input_beams,
    BathymetricPoint* __restrict__ output_points,
    const float* __restrict__ svp_depths,
    const float* __restrict__ svp_velocities,
    int svp_samples,
    const float* __restrict__ position,
    int num_beams,
    float yaw
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_beams) return;
    
    float range = input_beams[idx].range;
    float angle = input_beams[idx].angle;
    
    float corrected_range = ray_trace_svp(
        angle, svp_depths, svp_velocities, svp_samples, range
    );
    
    float across = corrected_range * sinf(angle);
    float z = -corrected_range * cosf(angle);
    
    // Rotate across-track swath perpendicular to vessel heading (yaw in ROS ENU)
    output_points[idx].x = position[0] - across * sinf(yaw);
    output_points[idx].y = position[1] + across * cosf(yaw);
    output_points[idx].z = position[2] + z;
    output_points[idx].intensity = input_beams[idx].intensity;
    output_points[idx].quality = input_beams[idx].quality;
}

cudaError_t launch_svp_correction(
    const BeamData* input_beams,
    BathymetricPoint* output_points,
    const SVPProfile& svp,
    const float* position,
    int num_beams,
    float yaw,
    cudaStream_t stream
) {
    int blocks = (num_beams + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    kernel_svp_correction<<<blocks, THREADS_PER_BLOCK, 0, stream>>>(
        input_beams, output_points,
        svp.depths, svp.velocities, svp.num_samples,
        position, num_beams, yaw
    );
    return cudaGetLastError();
}

__global__ void kernel_outlier_filter(
    BathymetricPoint* __restrict__ points,
    bool* __restrict__ valid_mask,
    int num_points,
    float threshold_sigma
) {
    extern __shared__ float shared_data[];
    
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int tid = threadIdx.x;
    
    if (idx < num_points) {
        shared_data[tid] = points[idx].z;
    } else {
        shared_data[tid] = 0.0f;
    }
    __syncthreads();
    
    for (unsigned int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (tid < s) {
            shared_data[tid] += shared_data[tid + s];
        }
        __syncthreads();
    }
    
    __shared__ float mean;
    if (tid == 0) {
        int remaining = num_points - static_cast<int>(blockIdx.x * blockDim.x);
        int count = remaining < static_cast<int>(blockDim.x) ? remaining : static_cast<int>(blockDim.x);
        mean = count > 0 ? (shared_data[0] / count) : 0.0f;
    }
    __syncthreads();
    
    if (idx < num_points) {
        shared_data[tid] = (points[idx].z - mean) * (points[idx].z - mean);
    } else {
        shared_data[tid] = 0.0f;
    }
    __syncthreads();
    
    for (unsigned int s = blockDim.x / 2; s > 0; s >>= 1) {
        if (tid < s) {
            shared_data[tid] += shared_data[tid + s];
        }
        __syncthreads();
    }
    
    __shared__ float variance;
    if (tid == 0) {
        int remaining = num_points - static_cast<int>(blockIdx.x * blockDim.x);
        int count = remaining < static_cast<int>(blockDim.x) ? remaining : static_cast<int>(blockDim.x);
        variance = count > 0 ? (shared_data[0] / count) : 0.0f;
    }
    __syncthreads();
    
    if (idx < num_points) {
        float stddev = sqrtf(variance);
        float z_diff = fabsf(points[idx].z - mean);
        valid_mask[idx] = (stddev < 1e-6f) || (z_diff <= threshold_sigma * stddev);
    }
}

cudaError_t launch_outlier_filter(
    BathymetricPoint* points,
    bool* valid_mask,
    int num_points,
    float threshold_sigma,
    cudaStream_t stream
) {
    int blocks = (num_points + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    size_t shared_mem = THREADS_PER_BLOCK * sizeof(float);
    
    kernel_outlier_filter<<<blocks, THREADS_PER_BLOCK, shared_mem, stream>>>(
        points, valid_mask, num_points, threshold_sigma
    );
    return cudaGetLastError();
}

__global__ void kernel_grid_generation(
    const BathymetricPoint* __restrict__ points,
    const bool* __restrict__ valid_mask,
    float* __restrict__ grid_depths,
    float* __restrict__ grid_quality,
    int* __restrict__ grid_counts,
    float origin_x,
    float origin_y,
    float resolution,
    int grid_width,
    int grid_height,
    int num_points
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_points) return;
    if (!valid_mask[idx]) return;
    
    float x = points[idx].x;
    float y = points[idx].y;
    
    int grid_x = static_cast<int>((x - origin_x) / resolution);
    int grid_y = static_cast<int>((y - origin_y) / resolution);
    
    if (grid_x < 0 || grid_x >= grid_width || grid_y < 0 || grid_y >= grid_height) return;
    
    int grid_idx = grid_y * grid_width + grid_x;
    
    atomicAdd(&grid_depths[grid_idx], points[idx].z);
    atomicAdd(&grid_quality[grid_idx], points[idx].quality);
    atomicAdd(&grid_counts[grid_idx], 1);
}

__global__ void kernel_finalize_grid(
    float* __restrict__ grid_depths,
    float* __restrict__ grid_quality,
    int* __restrict__ grid_counts,
    int grid_size
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= grid_size) return;
    
    int count = grid_counts[idx];
    if (count > 0) {
        grid_depths[idx] /= count;
        grid_quality[idx] /= count;
    } else {
        grid_depths[idx] = NAN;
        grid_quality[idx] = 0.0f;
    }
}

cudaError_t launch_grid_generation(
    const BathymetricPoint* points,
    const bool* valid_mask,
    float* grid_depths,
    float* grid_quality,
    int* grid_counts,
    const GridParams& params,
    int num_points,
    cudaStream_t stream
) {
    int blocks = (num_points + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    
    kernel_grid_generation<<<blocks, THREADS_PER_BLOCK, 0, stream>>>(
        points, valid_mask, grid_depths, grid_quality, grid_counts,
        params.origin_x, params.origin_y, params.resolution,
        params.width, params.height, num_points
    );
    
    return cudaGetLastError();
}

__global__ void kernel_georeferencing(
    const BathymetricPoint* __restrict__ local_points,
    BathymetricPoint* __restrict__ geo_points,
    const float* __restrict__ position,
    const float* __restrict__ orientation,
    int num_points
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_points) return;
    
    float x = local_points[idx].x;
    float y = local_points[idx].y;
    float z = local_points[idx].z;
    
    float roll = orientation[0];
    float pitch = orientation[1];
    float yaw = orientation[2];
    
    float3 rotated = rotate_by_motion(x, y, z, roll, pitch, yaw);
    
    geo_points[idx].x = position[0] + rotated.x;
    geo_points[idx].y = position[1] + rotated.y;
    geo_points[idx].z = position[2] + rotated.z;
    geo_points[idx].intensity = local_points[idx].intensity;
    geo_points[idx].quality = local_points[idx].quality;
}

cudaError_t launch_georeferencing(
    const BathymetricPoint* local_points,
    BathymetricPoint* geo_points,
    const float* position,
    const float* orientation,
    int num_points,
    cudaStream_t stream
) {
    int blocks = (num_points + THREADS_PER_BLOCK - 1) / THREADS_PER_BLOCK;
    kernel_georeferencing<<<blocks, THREADS_PER_BLOCK, 0, stream>>>(
        local_points, geo_points, position, orientation, num_points
    );
    return cudaGetLastError();
}

}
}
