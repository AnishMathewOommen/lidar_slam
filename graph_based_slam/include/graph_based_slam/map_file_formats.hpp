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


// Extra file formats for the saved map besides PCD: LAS 1.2, LAZ (LASzip-compressed LAS) and
// binary PLY. The encoders take the points through an accessor and return the file bytes, so
// they need neither PCL nor a filesystem and the bytes go through a MapOutputPort like the
// other bundle files. Every encoder is deterministic (no creation date, no host data), so the
// N-run byte-identity gates hold for these files as for map.pcd.

#ifndef GRAPH_BASED_SLAM__MAP_FILE_FORMATS_HPP_
#define GRAPH_BASED_SLAM__MAP_FILE_FORMATS_HPP_

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace graphslam
{
namespace map_formats
{

enum class MapFileFormat
{
  kLas,
  kLaz,
  kPly,
};

// "las", "laz" or "ply".
std::string formatName(MapFileFormat format);
// ".las", ".laz" or ".ply".
std::string formatExtension(MapFileFormat format);

struct ParsedFormats
{
  // In the order given, without duplicates.
  std::vector<MapFileFormat> formats;
  // One message per entry that is not a known format.
  std::vector<std::string> errors;
};

// Parses a comma/space-separated, case-insensitive list such as "las, laz,PLY". Empty entries
// are skipped; "pcd" is accepted and ignored (map.pcd is always written).
ParsedFormats parseMapFileFormats(const std::string & list);

// Whether this build can write LAZ (linked against LASzip).
bool lazSupported();

struct XyziPoint
{
  float x {0.0f};
  float y {0.0f};
  float z {0.0f};
  float intensity {0.0f};
};

using PointAt = std::function<XyziPoint(std::size_t)>;

struct LasOptions
{
  // Coordinate quantum in metres (0.001 = mm). Offsets are the floored minimum per axis, so
  // the int32 records keep full precision over +-2147 km at mm scale.
  double scale {0.001};
  // When set, a "LIDARSLAM" VLR (record 2) records the map frame's WGS84 origin, in the format
  // tools/colored_map/las_export.py writes and read_origin() reads.
  bool origin_set {false};
  double origin_latitude {0.0};
  double origin_longitude {0.0};
};

struct EncodeResult
{
  bool ok {false};
  std::string bytes;
  // Why ok is false.
  std::string error;
  // Points written (non-finite points are skipped).
  std::size_t points_written {0};
};

// LAS 1.2, point data format 0 (x, y, z, intensity). Intensity is rounded and clamped to
// [0, 65535].
EncodeResult encodeLas(std::size_t count, const PointAt & point_at, const LasOptions & options);

// The same points and header as encodeLas, LASzip-compressed. Fails when !lazSupported().
EncodeResult encodeLaz(std::size_t count, const PointAt & point_at, const LasOptions & options);

// binary_little_endian PLY 1.0 with float x, y, z, intensity vertices.
EncodeResult encodePly(std::size_t count, const PointAt & point_at);

EncodeResult encode(
  MapFileFormat format, std::size_t count, const PointAt & point_at, const LasOptions & options);

}  // namespace map_formats
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__MAP_FILE_FORMATS_HPP_
