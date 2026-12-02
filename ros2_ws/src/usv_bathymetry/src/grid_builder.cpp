#include "usv_bathymetry/bathymetry_processor.hpp"
#include <cmath>

namespace usv_bathymetry {

class GridBuilder {
public:
    GridBuilder(float resolution, int width, int height)
        : resolution_(resolution), width_(width), height_(height) {
        depths_.resize(width * height, 0.0f);
        counts_.resize(width * height, 0);
    }
    
    void addPoint(float x, float y, float z) {
        int gx = static_cast<int>(x / resolution_);
        int gy = static_cast<int>(y / resolution_);
        
        if (gx >= 0 && gx < width_ && gy >= 0 && gy < height_) {
            int idx = gy * width_ + gx;
            depths_[idx] += z;
            counts_[idx]++;
        }
    }
    
    float getDepth(int gx, int gy) const {
        if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) return NAN;
        int idx = gy * width_ + gx;
        return counts_[idx] > 0 ? depths_[idx] / counts_[idx] : NAN;
    }
    
private:
    float resolution_;
    int width_;
    int height_;
    std::vector<float> depths_;
    std::vector<int> counts_;
};

}
