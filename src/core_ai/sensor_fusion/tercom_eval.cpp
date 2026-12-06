#include "core_ai/sensor_fusion/tercom_eval.hpp"
#include <cmath>
#include <algorithm>
namespace CoreAI {
float TercomEvaluator::match_contour(float measured,const float* map,int n) const {
 if(!map||n<=0||!std::isfinite(measured))return 0.0f;
 double sum=0;int valid=0;
 for(int i=0;i<n;++i)if(std::isfinite(map[i])){sum+=std::abs(static_cast<double>(map[i])-measured);++valid;}
 if(!valid)return 0.0f;
 const double mae=sum/valid;
 return static_cast<float>(1.0/(1.0+mae/100.0));
}

bool TercomEvaluator::match_profile(const float* measured, std::size_t sample_count,
                                    const TerrainCandidate* candidates,
                                    std::size_t candidate_count,
                                    TerrainMatch& result) const {
 result=TerrainMatch{};
 if(!measured||!candidates||sample_count<3U||sample_count>256U||candidate_count==0U)return false;
 double measured_sum=0.0;
 for(std::size_t i=0U;i<sample_count;++i){
  if(!std::isfinite(measured[i]))return false;
  measured_sum+=static_cast<double>(measured[i]);
 }
 const double measured_mean=measured_sum/static_cast<double>(sample_count);
 bool found=false;
 for(std::size_t candidate_index=0U;candidate_index<candidate_count;++candidate_index){
  const auto& candidate=candidates[candidate_index];
  if(!std::isfinite(candidate.east_m)||!std::isfinite(candidate.north_m)||
     !candidate.elevation_profile_m||candidate.sample_count!=sample_count)continue;
  double terrain_sum=0.0;
  bool candidate_valid=true;
  for(std::size_t i=0U;i<sample_count;++i){
   if(!std::isfinite(candidate.elevation_profile_m[i])){
    candidate_valid=false;
    break;
   }
   terrain_sum+=static_cast<double>(candidate.elevation_profile_m[i]);
  }
  if(!candidate_valid)continue;
  const double terrain_mean=terrain_sum/static_cast<double>(sample_count);
  double squared_error_sum=0.0;
  for(std::size_t i=0U;i<sample_count;++i){
   const double residual=(static_cast<double>(measured[i])-measured_mean)-
                         (static_cast<double>(candidate.elevation_profile_m[i])-terrain_mean);
   squared_error_sum+=residual*residual;
  }
  const double rmse=std::sqrt(squared_error_sum/static_cast<double>(sample_count));
  if(!std::isfinite(rmse))continue;
  const double similarity=1.0/(1.0+rmse/100.0);
  if(!found||rmse<result.profile_rmse_m){
   found=true;
   result={candidate_index,candidate.east_m,candidate.north_m,rmse,similarity,true};
  }
 }
 return found;
}
}
