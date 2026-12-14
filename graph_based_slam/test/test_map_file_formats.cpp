// Copyright 2026 Sasaki
// All rights reserved.
//
// Software License Agreement (BSD 2-Clause Simplified License)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in
//    the documentation and/or other materials provided with the
//    distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "graph_based_slam/map_file_formats.hpp"

namespace
{

using graphslam::map_formats::EncodeResult;
using graphslam::map_formats::LasOptions;
using graphslam::map_formats::MapFileFormat;
using graphslam::map_formats::PointAt;
using graphslam::map_formats::XyziPoint;

template<typename T>
T readLe(const std::string & bytes, std::size_t offset)
{
  T value {};
  std::memcpy(&value, bytes.data() + offset, sizeof(T));  // tests run on little-endian hosts
  return value;
}

std::vector<XyziPoint> samplePoints()
{
  return {
    {1.5f, -2.25f, 3.0f, 10.0f},
    {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 1.0f},
    {-10.125f, 20.5f, -0.75f, 70000.0f},
    {0.0f, 0.0f, 0.0f, -4.0f},
  };
}

PointAt accessor(const std::vector<XyziPoint> & points)
{
  return [&points](std::size_t i) {return points[i];};
}

TEST(MapFileFormats, ParsesListCaseInsensitivelyWithoutDuplicates)
{
  const auto parsed = graphslam::map_formats::parseMapFileFormats(" LAS, ply ,las .laz,pcd,,");
  EXPECT_TRUE(parsed.errors.empty());
  ASSERT_EQ(parsed.formats.size(), 3u);
  EXPECT_EQ(parsed.formats[0], MapFileFormat::kLas);
  EXPECT_EQ(parsed.formats[1], MapFileFormat::kPly);
  EXPECT_EQ(parsed.formats[2], MapFileFormat::kLaz);
  EXPECT_TRUE(graphslam::map_formats::parseMapFileFormats("").formats.empty());
}

TEST(MapFileFormats, ReportsUnknownFormats)
{
  const auto parsed = graphslam::map_formats::parseMapFileFormats("las,e57");
  ASSERT_EQ(parsed.formats.size(), 1u);
  ASSERT_EQ(parsed.errors.size(), 1u);
  EXPECT_NE(parsed.errors[0].find("e57"), std::string::npos);
}

TEST(MapFileFormats, LasHeaderAndRecords)
{
  const auto points = samplePoints();
  const EncodeResult las =
    graphslam::map_formats::encodeLas(points.size(), accessor(points), LasOptions{});
  ASSERT_TRUE(las.ok) << las.error;
  EXPECT_EQ(las.points_written, 3u);
  ASSERT_EQ(las.bytes.size(), 227u + 3u * 20u);
  EXPECT_EQ(las.bytes.substr(0, 4), "LASF");
  EXPECT_EQ(readLe<std::uint8_t>(las.bytes, 24), 1);
  EXPECT_EQ(readLe<std::uint8_t>(las.bytes, 25), 2);
  EXPECT_EQ(readLe<std::uint16_t>(las.bytes, 94), 227);
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 96), 227u);
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 100), 0u);
  EXPECT_EQ(readLe<std::uint8_t>(las.bytes, 104), 0);
  EXPECT_EQ(readLe<std::uint16_t>(las.bytes, 105), 20);
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 107), 3u);
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 111), 3u);
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 131), 0.001);
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 155), -11.0);  // x offset: floor(min x)
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 163), -3.0);
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 171), -1.0);
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 179), 1.5);  // max x
  EXPECT_DOUBLE_EQ(readLe<double>(las.bytes, 187), -10.125);  // min x

  // Second finite point: (-10.125, 20.5, -0.75), intensity clamped.
  const std::size_t rec = 227 + 20;
  EXPECT_EQ(readLe<std::int32_t>(las.bytes, rec + 0), 875);
  EXPECT_EQ(readLe<std::int32_t>(las.bytes, rec + 4), 23500);
  EXPECT_EQ(readLe<std::int32_t>(las.bytes, rec + 8), 250);
  EXPECT_EQ(readLe<std::uint16_t>(las.bytes, rec + 12), 65535);
  EXPECT_EQ(readLe<std::uint8_t>(las.bytes, rec + 14), 0x09);
  // Negative intensity is stored as 0.
  EXPECT_EQ(readLe<std::uint16_t>(las.bytes, 227 + 40 + 12), 0);
}

TEST(MapFileFormats, LasOriginVlr)
{
  const auto points = samplePoints();
  LasOptions options;
  options.origin_set = true;
  options.origin_latitude = 35.5;
  options.origin_longitude = 139.25;
  const EncodeResult las =
    graphslam::map_formats::encodeLas(points.size(), accessor(points), options);
  ASSERT_TRUE(las.ok) << las.error;
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 100), 1u);
  const auto length = readLe<std::uint16_t>(las.bytes, 227 + 20);
  EXPECT_EQ(las.bytes.substr(227 + 2, 9), "LIDARSLAM");
  EXPECT_EQ(readLe<std::uint16_t>(las.bytes, 227 + 18), 2);
  EXPECT_EQ(las.bytes.substr(227 + 54, length), "enu_origin_wgs84 lat=35.5 lon=139.25");
  EXPECT_EQ(readLe<std::uint32_t>(las.bytes, 96), 227u + 54u + length);
  EXPECT_EQ(las.bytes.size(), 227u + 54u + length + 3u * 20u);
}

TEST(MapFileFormats, LasRejectsExtentBeyondInt32)
{
  const std::vector<XyziPoint> points{{0.0f, 0.0f, 0.0f, 0.0f}, {3.0e6f, 0.0f, 0.0f, 0.0f}};
  const EncodeResult las =
    graphslam::map_formats::encodeLas(points.size(), accessor(points), LasOptions{});
  EXPECT_FALSE(las.ok);
  EXPECT_FALSE(las.error.empty());
}

TEST(MapFileFormats, EmptyCloudGivesValidFiles)
{
  const std::vector<XyziPoint> points;
  const EncodeResult las =
    graphslam::map_formats::encodeLas(0, accessor(points), LasOptions{});
  ASSERT_TRUE(las.ok);
  EXPECT_EQ(las.bytes.size(), 227u);
  const EncodeResult ply = graphslam::map_formats::encodePly(0, accessor(points));
  ASSERT_TRUE(ply.ok);
  EXPECT_NE(ply.bytes.find("element vertex 0\n"), std::string::npos);
}

TEST(MapFileFormats, PlyHeaderAndBody)
{
  const auto points = samplePoints();
  const EncodeResult ply = graphslam::map_formats::encodePly(points.size(), accessor(points));
  ASSERT_TRUE(ply.ok);
  const std::size_t end = ply.bytes.find("end_header\n");
  ASSERT_NE(end, std::string::npos);
  const std::string header = ply.bytes.substr(0, end);
  EXPECT_EQ(header.rfind("ply\nformat binary_little_endian 1.0\n", 0), 0u);
  EXPECT_NE(header.find("element vertex 3\n"), std::string::npos);
  EXPECT_NE(header.find("property float intensity\n"), std::string::npos);
  const std::size_t body = end + std::string("end_header\n").size();
  ASSERT_EQ(ply.bytes.size(), body + 3u * 16u);
  EXPECT_FLOAT_EQ(readLe<float>(ply.bytes, body + 16), -10.125f);
  EXPECT_FLOAT_EQ(readLe<float>(ply.bytes, body + 28), 70000.0f);
}

TEST(MapFileFormats, EncodingIsDeterministic)
{
  const auto points = samplePoints();
  for (const auto format : {MapFileFormat::kLas, MapFileFormat::kLaz, MapFileFormat::kPly}) {
    if (format == MapFileFormat::kLaz && !graphslam::map_formats::lazSupported()) {
      continue;
    }
    const auto a =
      graphslam::map_formats::encode(format, points.size(), accessor(points), LasOptions{});
    const auto b =
      graphslam::map_formats::encode(format, points.size(), accessor(points), LasOptions{});
    ASSERT_TRUE(a.ok) << a.error;
    EXPECT_EQ(a.bytes, b.bytes) << graphslam::map_formats::formatName(format);
  }
}

TEST(MapFileFormats, LazCompressesOrReportsMissingLaszip)
{
  std::vector<XyziPoint> points;
  for (int i = 0; i < 5000; ++i) {
    points.push_back(
      {static_cast<float>(i) * 0.01f, std::sin(static_cast<float>(i) * 0.01f), 1.0f,
        static_cast<float>(i % 256)});
  }
  LasOptions options;
  options.origin_set = true;
  options.origin_latitude = 35.0;
  options.origin_longitude = 139.0;
  const EncodeResult laz =
    graphslam::map_formats::encodeLaz(points.size(), accessor(points), options);
  if (!graphslam::map_formats::lazSupported()) {
    EXPECT_FALSE(laz.ok);
    EXPECT_NE(laz.error.find("LASzip"), std::string::npos);
    return;
  }
  ASSERT_TRUE(laz.ok) << laz.error;
  EXPECT_EQ(laz.points_written, points.size());
  EXPECT_EQ(laz.bytes.substr(0, 4), "LASF");
  // Point format 0 with the LASzip compression bit set.
  EXPECT_EQ(readLe<std::uint8_t>(laz.bytes, 104) & 0x7F, 0);
  EXPECT_NE(readLe<std::uint8_t>(laz.bytes, 104) & 0x80, 0);
  EXPECT_EQ(readLe<std::uint32_t>(laz.bytes, 107), points.size());
  const EncodeResult las =
    graphslam::map_formats::encodeLas(points.size(), accessor(points), options);
  EXPECT_LT(laz.bytes.size(), las.bytes.size());
}

}  // namespace
