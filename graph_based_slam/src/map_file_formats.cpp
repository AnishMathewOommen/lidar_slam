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


#include "graph_based_slam/map_file_formats.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#ifdef GRAPH_BASED_SLAM_HAVE_LASZIP
#include <laszip/laszip_api.h>
#endif

namespace graphslam
{
namespace map_formats
{
namespace
{

constexpr std::uint16_t kLasHeaderSize = 227;
constexpr std::uint16_t kLasVlrHeaderSize = 54;
constexpr std::uint16_t kLasPointFormat0Size = 20;
constexpr std::uint16_t kOriginVlrRecordId = 2;
constexpr char kOriginVlrUserId[] = "LIDARSLAM";
constexpr char kOriginVlrDescription[] = "ENU local-frame WGS84 origin";
constexpr char kSystemIdentifier[] = "lidarslam-ros2";
constexpr char kGeneratingSoftware[] = "graph_based_slam";

// Little-endian byte writer (the LAS and PLY files are little-endian on every host).
class ByteWriter
{
public:
  explicit ByteWriter(std::string & out)
  : out_(out) {}

  template<typename T>
  void put(T value)
  {
    std::array<unsigned char, sizeof(T)> raw {};
    std::memcpy(raw.data(), &value, sizeof(T));
    if (!hostIsLittleEndian()) {
      std::reverse(raw.begin(), raw.end());
    }
    out_.append(reinterpret_cast<const char *>(raw.data()), raw.size());
  }

  // `text` truncated or zero-padded to `size` bytes.
  void putFixed(const std::string & text, std::size_t size)
  {
    std::string field = text.substr(0, size);
    field.resize(size, '\0');
    out_ += field;
  }

  void putBytes(const std::string & bytes) {out_ += bytes;}

private:
  static bool hostIsLittleEndian()
  {
    const std::uint16_t probe = 1;
    unsigned char first = 0;
    std::memcpy(&first, &probe, 1);
    return first == 1;
  }

  std::string & out_;
};

bool finitePoint(const XyziPoint & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

std::uint16_t lasIntensity(float intensity)
{
  if (!std::isfinite(intensity) || intensity <= 0.0f) {
    return 0;
  }
  if (intensity >= 65535.0f) {
    return 65535;
  }
  return static_cast<std::uint16_t>(std::lround(intensity));
}

std::string originVlrPayload(const LasOptions & options)
{
  std::ostringstream text;
  text << std::setprecision(17) << "enu_origin_wgs84 lat=" << options.origin_latitude <<
    " lon=" << options.origin_longitude;
  return text.str();
}

// The quantized records and the header values shared by LAS and LAZ.
struct LasLayout
{
  std::array<double, 3> scale {};
  std::array<double, 3> offset {};
  std::array<double, 3> min {};
  std::array<double, 3> max {};
  std::size_t finite_points {0};
  std::string error;
};

bool quantize(double value, double offset, double scale, std::int32_t & out)
{
  const double q = std::round((value - offset) / scale);
  if (q < static_cast<double>(std::numeric_limits<std::int32_t>::min()) ||
    q > static_cast<double>(std::numeric_limits<std::int32_t>::max()))
  {
    return false;
  }
  out = static_cast<std::int32_t>(q);
  return true;
}

LasLayout lasLayout(std::size_t count, const PointAt & point_at, const LasOptions & options)
{
  LasLayout layout;
  if (!std::isfinite(options.scale) || options.scale <= 0.0) {
    layout.error = "LAS scale must be finite and > 0";
    return layout;
  }
  layout.scale = {options.scale, options.scale, options.scale};
  std::array<double, 3> lo {
    std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
    std::numeric_limits<double>::max()};
  std::array<double, 3> hi {
    std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(),
    std::numeric_limits<double>::lowest()};
  for (std::size_t i = 0; i < count; ++i) {
    const XyziPoint p = point_at(i);
    if (!finitePoint(p)) {
      continue;
    }
    const std::array<double, 3> v {p.x, p.y, p.z};
    for (std::size_t a = 0; a < 3; ++a) {
      lo[a] = std::min(lo[a], v[a]);
      hi[a] = std::max(hi[a], v[a]);
    }
    ++layout.finite_points;
  }
  if (layout.finite_points > std::numeric_limits<std::uint32_t>::max()) {
    layout.error = "too many points for LAS 1.2 (more than 2^32 - 1)";
    return layout;
  }
  if (layout.finite_points == 0) {
    return layout;  // offsets, min and max stay 0
  }
  for (std::size_t a = 0; a < 3; ++a) {
    layout.offset[a] = std::floor(lo[a]);
    std::int32_t qlo = 0;
    std::int32_t qhi = 0;
    if (!quantize(lo[a], layout.offset[a], options.scale, qlo) ||
      !quantize(hi[a], layout.offset[a], options.scale, qhi))
    {
      layout.error = "map extent does not fit LAS int32 coordinates at scale " +
        std::to_string(options.scale);
      return layout;
    }
    layout.min[a] = layout.offset[a] + qlo * options.scale;
    layout.max[a] = layout.offset[a] + qhi * options.scale;
  }
  return layout;
}

#ifdef GRAPH_BASED_SLAM_HAVE_LASZIP
std::string laszipError(laszip_POINTER writer, const std::string & what)
{
  laszip_CHAR * message = nullptr;
  if (writer != nullptr && laszip_get_error(writer, &message) == 0 && message != nullptr) {
    return what + ": " + message;
  }
  return what;
}
#endif

}  // namespace

std::string formatName(MapFileFormat format)
{
  switch (format) {
    case MapFileFormat::kLas:
      return "las";
    case MapFileFormat::kLaz:
      return "laz";
    case MapFileFormat::kPly:
      return "ply";
  }
  return "";
}

std::string formatExtension(MapFileFormat format)
{
  return "." + formatName(format);
}

ParsedFormats parseMapFileFormats(const std::string & list)
{
  ParsedFormats parsed;
  std::string token;
  const auto flush = [&parsed, &token]() {
      if (token.empty()) {
        return;
      }
      std::string name = token;
      token.clear();
      std::transform(
        name.begin(), name.end(), name.begin(),
        [](unsigned char c) {return static_cast<char>(std::tolower(c));});
      if (!name.empty() && name.front() == '.') {
        name.erase(0, 1);
      }
      MapFileFormat format = MapFileFormat::kLas;
      if (name == "las") {
        format = MapFileFormat::kLas;
      } else if (name == "laz") {
        format = MapFileFormat::kLaz;
      } else if (name == "ply") {
        format = MapFileFormat::kPly;
      } else if (name == "pcd") {
        return;
      } else {
        parsed.errors.push_back(
          "unknown map file format '" + name + "' (expected las, laz, ply or pcd)");
        return;
      }
      if (std::find(parsed.formats.begin(), parsed.formats.end(), format) ==
        parsed.formats.end())
      {
        parsed.formats.push_back(format);
      }
    };
  for (const char c : list) {
    if (c == ',' || std::isspace(static_cast<unsigned char>(c)) != 0) {
      flush();
    } else {
      token.push_back(c);
    }
  }
  flush();
  return parsed;
}

bool lazSupported()
{
#ifdef GRAPH_BASED_SLAM_HAVE_LASZIP
  return true;
#else
  return false;
#endif
}

EncodeResult encodeLas(std::size_t count, const PointAt & point_at, const LasOptions & options)
{
  EncodeResult result;
  const LasLayout layout = lasLayout(count, point_at, options);
  if (!layout.error.empty()) {
    result.error = layout.error;
    return result;
  }
  const std::string origin = options.origin_set ? originVlrPayload(options) : std::string();
  const std::uint32_t vlr_count = options.origin_set ? 1U : 0U;
  const std::uint32_t point_offset =
    kLasHeaderSize + (options.origin_set ? kLasVlrHeaderSize + origin.size() : 0U);
  const auto points = static_cast<std::uint32_t>(layout.finite_points);

  result.bytes.reserve(point_offset + layout.finite_points * kLasPointFormat0Size);
  ByteWriter w(result.bytes);
  w.putFixed("LASF", 4);
  w.put<std::uint16_t>(0);  // file source id
  w.put<std::uint16_t>(0);  // global encoding
  w.putFixed("", 16);  // project GUID
  w.put<std::uint8_t>(1);
  w.put<std::uint8_t>(2);
  w.putFixed(kSystemIdentifier, 32);
  w.putFixed(kGeneratingSoftware, 32);
  w.put<std::uint16_t>(0);  // creation day: left 0 so the bytes do not depend on the date
  w.put<std::uint16_t>(0);  // creation year
  w.put<std::uint16_t>(kLasHeaderSize);
  w.put<std::uint32_t>(point_offset);
  w.put<std::uint32_t>(vlr_count);
  w.put<std::uint8_t>(0);  // point data format 0
  w.put<std::uint16_t>(kLasPointFormat0Size);
  w.put<std::uint32_t>(points);
  w.put<std::uint32_t>(points);  // every point is return 1 of 1
  for (int r = 1; r < 5; ++r) {
    w.put<std::uint32_t>(0);
  }
  for (const double s : layout.scale) {
    w.put<double>(s);
  }
  for (const double o : layout.offset) {
    w.put<double>(o);
  }
  for (std::size_t a = 0; a < 3; ++a) {
    w.put<double>(layout.max[a]);
    w.put<double>(layout.min[a]);
  }

  if (options.origin_set) {
    w.put<std::uint16_t>(0);  // reserved
    w.putFixed(kOriginVlrUserId, 16);
    w.put<std::uint16_t>(kOriginVlrRecordId);
    w.put<std::uint16_t>(static_cast<std::uint16_t>(origin.size()));
    w.putFixed(kOriginVlrDescription, 32);
    w.putBytes(origin);
  }

  for (std::size_t i = 0; i < count; ++i) {
    const XyziPoint p = point_at(i);
    if (!finitePoint(p)) {
      continue;
    }
    std::array<std::int32_t, 3> q {};
    const std::array<double, 3> v {p.x, p.y, p.z};
    for (std::size_t a = 0; a < 3; ++a) {
      quantize(v[a], layout.offset[a], layout.scale[a], q[a]);  // in range: checked by lasLayout
      w.put<std::int32_t>(q[a]);
    }
    w.put<std::uint16_t>(lasIntensity(p.intensity));
    w.put<std::uint8_t>(0x09);  // return number 1, number of returns 1
    w.put<std::uint8_t>(0);  // classification: never classified
    w.put<std::int8_t>(0);  // scan angle rank
    w.put<std::uint8_t>(0);  // user data
    w.put<std::uint16_t>(0);  // point source id
  }
  result.points_written = layout.finite_points;
  result.ok = true;
  return result;
}

EncodeResult encodeLaz(std::size_t count, const PointAt & point_at, const LasOptions & options)
{
  EncodeResult result;
#ifndef GRAPH_BASED_SLAM_HAVE_LASZIP
  (void)count;
  (void)point_at;
  (void)options;
  result.error = "LAZ output needs LASzip; rebuild graph_based_slam with liblaszip-dev installed";
  return result;
#else
  const LasLayout layout = lasLayout(count, point_at, options);
  if (!layout.error.empty()) {
    result.error = layout.error;
    return result;
  }
  laszip_POINTER writer = nullptr;
  if (laszip_create(&writer) != 0 || writer == nullptr) {
    result.error = "laszip_create failed";
    return result;
  }
  const auto fail = [&result, &writer](const std::string & what) {
      result.error = laszipError(writer, what);
      result.bytes.clear();
      laszip_destroy(writer);
      return result;
    };

  laszip_header * header = nullptr;
  if (laszip_get_header_pointer(writer, &header) != 0 || header == nullptr) {
    return fail("laszip_get_header_pointer failed");
  }
  const auto copy_fixed = [](laszip_CHAR * field, std::size_t size, const char * text) {
      std::memset(field, 0, size);
      std::strncpy(field, text, size);
    };
  header->file_source_ID = 0;
  header->global_encoding = 0;
  header->version_major = 1;
  header->version_minor = 2;
  copy_fixed(header->system_identifier, sizeof(header->system_identifier), kSystemIdentifier);
  copy_fixed(
    header->generating_software, sizeof(header->generating_software), kGeneratingSoftware);
  header->file_creation_day = 0;
  header->file_creation_year = 0;
  header->point_data_format = 0;
  header->point_data_record_length = kLasPointFormat0Size;
  const auto points = static_cast<laszip_U32>(layout.finite_points);
  header->number_of_point_records = points;
  header->number_of_points_by_return[0] = points;
  for (int r = 1; r < 5; ++r) {
    header->number_of_points_by_return[r] = 0;
  }
  header->x_scale_factor = layout.scale[0];
  header->y_scale_factor = layout.scale[1];
  header->z_scale_factor = layout.scale[2];
  header->x_offset = layout.offset[0];
  header->y_offset = layout.offset[1];
  header->z_offset = layout.offset[2];
  header->min_x = layout.min[0];
  header->max_x = layout.max[0];
  header->min_y = layout.min[1];
  header->max_y = layout.max[1];
  header->min_z = layout.min[2];
  header->max_z = layout.max[2];

  if (options.origin_set) {
    const std::string origin = originVlrPayload(options);
    std::vector<laszip_U8> data(origin.begin(), origin.end());
    if (laszip_add_vlr(
        writer, kOriginVlrUserId, kOriginVlrRecordId,
        static_cast<laszip_U16>(data.size()), kOriginVlrDescription, data.data()) != 0)
    {
      return fail("laszip_add_vlr failed");
    }
  }

  std::ostringstream stream(std::ios::out | std::ios::binary);
  if (laszip_open_writer_stream(writer, stream, 1, 0) != 0) {
    return fail("laszip_open_writer_stream failed");
  }
  laszip_point * point = nullptr;
  if (laszip_get_point_pointer(writer, &point) != 0 || point == nullptr) {
    return fail("laszip_get_point_pointer failed");
  }
  for (std::size_t i = 0; i < count; ++i) {
    const XyziPoint p = point_at(i);
    if (!finitePoint(p)) {
      continue;
    }
    std::int32_t qx = 0;
    std::int32_t qy = 0;
    std::int32_t qz = 0;
    quantize(p.x, layout.offset[0], layout.scale[0], qx);
    quantize(p.y, layout.offset[1], layout.scale[1], qy);
    quantize(p.z, layout.offset[2], layout.scale[2], qz);
    point->X = qx;
    point->Y = qy;
    point->Z = qz;
    point->intensity = lasIntensity(p.intensity);
    point->return_number = 1;
    point->number_of_returns = 1;
    point->classification = 0;
    point->scan_angle_rank = 0;
    point->user_data = 0;
    point->point_source_ID = 0;
    if (laszip_write_point(writer) != 0) {
      return fail("laszip_write_point failed");
    }
  }
  if (laszip_close_writer(writer) != 0) {
    return fail("laszip_close_writer failed");
  }
  laszip_destroy(writer);
  result.bytes = stream.str();
  result.points_written = layout.finite_points;
  result.ok = true;
  return result;
#endif
}

EncodeResult encodePly(std::size_t count, const PointAt & point_at)
{
  EncodeResult result;
  std::size_t finite = 0;
  for (std::size_t i = 0; i < count; ++i) {
    if (finitePoint(point_at(i))) {
      ++finite;
    }
  }
  std::ostringstream header;
  header << "ply\n"
         << "format binary_little_endian 1.0\n"
         << "comment generated by " << kGeneratingSoftware << " (" << kSystemIdentifier << ")\n"
         << "element vertex " << finite << "\n"
         << "property float x\n"
         << "property float y\n"
         << "property float z\n"
         << "property float intensity\n"
         << "end_header\n";
  result.bytes = header.str();
  result.bytes.reserve(result.bytes.size() + finite * 4 * sizeof(float));
  ByteWriter w(result.bytes);
  for (std::size_t i = 0; i < count; ++i) {
    const XyziPoint p = point_at(i);
    if (!finitePoint(p)) {
      continue;
    }
    w.put<float>(p.x);
    w.put<float>(p.y);
    w.put<float>(p.z);
    w.put<float>(p.intensity);
  }
  result.points_written = finite;
  result.ok = true;
  return result;
}

EncodeResult encode(
  MapFileFormat format, std::size_t count, const PointAt & point_at, const LasOptions & options)
{
  switch (format) {
    case MapFileFormat::kLas:
      return encodeLas(count, point_at, options);
    case MapFileFormat::kLaz:
      return encodeLaz(count, point_at, options);
    case MapFileFormat::kPly:
      return encodePly(count, point_at);
  }
  EncodeResult result;
  result.error = "unknown map file format";
  return result;
}

}  // namespace map_formats
}  // namespace graphslam
