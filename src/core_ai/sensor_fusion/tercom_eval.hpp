#ifndef TERCOM_EVAL_HPP
#define TERCOM_EVAL_HPP
#include <cstddef>
namespace CoreAI {
struct TerrainCandidate {
    double east_m{0.0};
    double north_m{0.0};
    const float* elevation_profile_m{nullptr};
    std::size_t sample_count{0U};
};
struct TerrainMatch {
    std::size_t candidate_index{0U};
    double east_m{0.0};
    double north_m{0.0};
    double profile_rmse_m{0.0};
    double similarity{0.0};
    bool valid{false};
};
class TercomEvaluator {
public:
 void init() {}
 // Returns a synthetic single-observation map similarity in [0,1].
 float match_contour(float measured_altitude,const float* elevation_map,int map_size) const;
 bool match_profile(const float* measured_altitude_profile_m, std::size_t sample_count,
                    const TerrainCandidate* candidates, std::size_t candidate_count,
                    TerrainMatch& result) const;
};
}
#endif
