/**
 * @file turbo_pipeline_build_check.cpp
 * @brief Instantiates OdometryPipeline with the turbo and the CPU baseline configurations.
 */
#include "odometry_pipeline/odometry_pipeline.hpp"
#include "odometry_pipeline/odometry_pipeline_impl.hpp"

template class tam::core::state::OdometryPipeline<tam::core::state::types::TURBO_GICP_EXT>;
template class tam::core::state::OdometryPipeline<tam::core::state::types::TURBO_ICP_EXT>;
template class tam::core::state::OdometryPipeline<tam::core::state::types::GICP_EXT>;
