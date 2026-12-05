// Copyright (c) 2026, nevlife. SPDX-License-Identifier: BSD-3-Clause

#include <gmock/gmock.h>

#include "rviz_default_plugins/displays/pointcloud/auto_point_stride.hpp"

using rviz_default_plugins::AutoPointStride;

TEST(AutoPointStride, stays_at_one_while_frames_are_on_time) {
  AutoPointStride stride;
  for (int i = 0; i < 300; ++i) {
    stride.frame(33.3);
  }
  EXPECT_EQ(stride.stride(), 1u);
}

TEST(AutoPointStride, doubles_on_slow_frames_up_to_the_limit_and_halves_when_fast) {
  AutoPointStride stride;
  stride.frame(80.0);
  EXPECT_EQ(stride.stride(), 2u);
  for (int i = 0; i < 100; ++i) {
    stride.frame(80.0);
  }
  EXPECT_EQ(stride.stride(), AutoPointStride::max_stride);
  int frames = 0;
  while (stride.stride() == AutoPointStride::max_stride && frames < 1000) {
    stride.frame(33.3);
    ++frames;
  }
  EXPECT_GE(frames, AutoPointStride::fast_frames);
  EXPECT_EQ(stride.stride(), AutoPointStride::max_stride / 2);
}

TEST(AutoPointStride, a_single_late_frame_does_not_raise_it) {
  AutoPointStride stride;
  for (int i = 0; i < 50; ++i) {
    stride.frame(33.3);
  }
  stride.frame(100.0);
  EXPECT_EQ(stride.stride(), 1u);
}
