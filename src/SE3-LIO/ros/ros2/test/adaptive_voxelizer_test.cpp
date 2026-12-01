#include <gtest/gtest.h>
#include "common/adaptive_voxelizer.h"
#include <limits>

namespace {
se3_lio::LiDAR denseCloud() {
    se3_lio::LiDAR cloud;
    for (int x=-15;x<15;++x) for (int y=-15;y<15;++y) for (int z=-15;z<15;++z) {
        CustomPointType p;
        p.x=x*.025f;p.y=y*.025f;p.z=z*.025f;
        p.intensity=static_cast<float>(cloud.points.size());
        p.timestamp=cloud.points.size()*1e-6;
        cloud.points.push_back(p);
    }
    return cloud;
}

TEST(AdaptiveVoxelizer, DisabledPreservesLegacySamplesAndFields) {
    auto actual=denseCloud(),expected=actual;
    se3_lio::downsampleCloud(expected,.3);
    se3_lio::AdaptiveVoxelizer sampler({},.3);
    const auto stats=sampler.process(actual,1.0);
    ASSERT_EQ(actual.points.size(),expected.points.size());
    for (std::size_t i=0;i<actual.points.size();++i) {
        EXPECT_EQ(actual.points[i].getVector3fMap(),expected.points[i].getVector3fMap());
        EXPECT_FLOAT_EQ(actual.points[i].intensity,expected.points[i].intensity);
        EXPECT_DOUBLE_EQ(actual.points[i].timestamp,expected.points[i].timestamp);
    }
    EXPECT_DOUBLE_EQ(stats.leaf_size,.3);
}

TEST(AdaptiveVoxelizer, RecoversPointsInConfinedSceneWithoutInventingReturns) {
    se3_lio::AdaptiveVoxelizationConfig cfg;cfg.enable=true;
    const auto raw=denseCloud();
    se3_lio::AdaptiveVoxelizer sampler(cfg,.3);
    se3_lio::SamplingStats stats,first;
    for (int i=0;i<100;++i) {
        auto cloud=raw;stats=sampler.process(cloud,1.0+i*.1);
        if (i==0) first=stats;
        EXPECT_GE(stats.leaf_size,cfg.min_leaf_size);
        EXPECT_LE(stats.leaf_size,cfg.max_leaf_size);
        EXPECT_LE(cloud.points.size(),raw.points.size());
        for (const auto &p:cloud.points) {
            const auto &source=raw.points.at(static_cast<std::size_t>(p.intensity));
            EXPECT_EQ(p.getVector3fMap(),source.getVector3fMap());
            EXPECT_DOUBLE_EQ(p.timestamp,source.timestamp);
        }
    }
    EXPECT_LT(stats.leaf_size,.15);
    EXPECT_GT(stats.sampled_points,first.sampled_points*5);
    EXPECT_LT(std::abs(static_cast<double>(stats.sampled_points)-stats.setpoint),stats.setpoint*.4);
}

TEST(AdaptiveVoxelizer, SparseAndEmptyScansStayBoundedAndTimeResetIsRepeatable) {
    se3_lio::AdaptiveVoxelizationConfig cfg;cfg.enable=true;
    se3_lio::AdaptiveVoxelizer sampler(cfg,.3);
    se3_lio::LiDAR sparse;CustomPointType p;p.x=1;sparse.points.push_back(p);
    for (int i=0;i<100;++i) {
        auto c=sparse;const auto s=sampler.process(c,1+i*.1);
        EXPECT_EQ(s.sampled_points,1u);EXPECT_TRUE(std::isfinite(s.leaf_size));
    }
    se3_lio::LiDAR empty;EXPECT_EQ(sampler.process(empty,12).sampled_points,0u);
    auto c=sparse,d=sparse;
    const auto reset=sampler.process(c,0);
    se3_lio::AdaptiveVoxelizer fresh(cfg,.3);
    EXPECT_DOUBLE_EQ(reset.leaf_size,fresh.process(d,0).leaf_size);
    EXPECT_THROW(sampler.process(empty,std::numeric_limits<double>::quiet_NaN()),std::invalid_argument);
}

TEST(AdaptiveVoxelizer, RejectsInvalidControllerConfiguration) {
    se3_lio::AdaptiveVoxelizationConfig cfg;
    cfg.window_size=0;EXPECT_THROW((se3_lio::AdaptiveVoxelizer(cfg,.3)),std::invalid_argument);
    cfg={};cfg.min_points=0;EXPECT_THROW((se3_lio::AdaptiveVoxelizer(cfg,.3)),std::invalid_argument);
    cfg={};cfg.min_leaf_size=2;EXPECT_THROW((se3_lio::AdaptiveVoxelizer(cfg,.3)),std::invalid_argument);
    cfg={};cfg.p_gain_max=-1;EXPECT_THROW((se3_lio::AdaptiveVoxelizer(cfg,.3)),std::invalid_argument);
    cfg={};EXPECT_THROW((se3_lio::AdaptiveVoxelizer(cfg,0)),std::invalid_argument);
}
}  // namespace
