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


// map_format_convert: writes a saved map (PCD or PLY, x/y/z and optional intensity) as LAS, LAZ
// or PLY with the encoders the map save uses for map_export_formats (map_file_formats.hpp), so
// maps saved before map_export_formats existed can be converted without Python or laspy.

#include <pcl/io/pcd_io.h>  // NOLINT(build/include_order)
#include <pcl/io/ply_io.h>  // NOLINT(build/include_order)
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cctype>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "graph_based_slam/map_file_formats.hpp"

namespace
{

namespace mf = graphslam::map_formats;

void printUsage(const char * program)
{
  std::cerr <<
    "usage: " << program << " INPUT.{pcd,ply} OUTPUT.{las,laz,ply} [OUTPUT ...]\n"
    "         [--scale METRES] [--origin-lat DEG --origin-lon DEG]\n"
    "         [--projector-info map_projector_info.yaml]\n"
    "  --scale           LAS/LAZ coordinate quantum (default 0.001)\n"
    "  --origin-lat/lon  WGS84 origin of the map frame, stored as a LIDARSLAM VLR in LAS/LAZ\n"
    "  --projector-info  read the origin from a map bundle's map_projector_info.yaml\n"
    "  LAZ output: " <<
    (mf::lazSupported() ? "available" : "not available (built without LASzip)") << "\n";
}

std::string lowerExtension(const std::string & path)
{
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string::npos) {
    return "";
  }
  std::string ext = path.substr(dot + 1);
  std::transform(
    ext.begin(), ext.end(), ext.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return ext;
}

// The map_origin latitude/longitude of a LocalCartesian map_projector_info.yaml.
bool readProjectorOrigin(const std::string & path, mf::LasOptions & options)
{
  std::ifstream in(path);
  if (!in) {
    std::cerr << "cannot read " << path << '\n';
    return false;
  }
  bool has_lat = false;
  bool has_lon = false;
  std::string line;
  while (std::getline(in, line)) {
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    std::string key = line.substr(0, colon);
    key.erase(0, key.find_first_not_of(" \t"));
    const std::string value = line.substr(colon + 1);
    if (key == "latitude") {
      options.origin_latitude = std::stod(value);
      has_lat = true;
    } else if (key == "longitude") {
      options.origin_longitude = std::stod(value);
      has_lon = true;
    }
  }
  options.origin_set = has_lat && has_lon;
  if (!options.origin_set) {
    std::cerr << path << " has no map_origin (Local projector); writing without an origin\n";
  }
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::vector<std::string> positional;
  mf::LasOptions options;
  bool has_lat = false;
  bool has_lon = false;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      const auto next = [&]() -> std::string {
          if (i + 1 >= argc) {
            throw std::invalid_argument(arg + " needs a value");
          }
          return argv[++i];
        };
      if (arg == "-h" || arg == "--help") {
        printUsage(argv[0]);
        return 0;
      } else if (arg == "--scale") {
        options.scale = std::stod(next());
      } else if (arg == "--origin-lat") {
        options.origin_latitude = std::stod(next());
        has_lat = true;
      } else if (arg == "--origin-lon") {
        options.origin_longitude = std::stod(next());
        has_lon = true;
      } else if (arg == "--projector-info") {
        if (!readProjectorOrigin(next(), options)) {
          return 1;
        }
      } else if (!arg.empty() && arg[0] == '-') {
        throw std::invalid_argument("unknown option " + arg);
      } else {
        positional.push_back(arg);
      }
    }
  } catch (const std::exception & error) {
    std::cerr << "invalid argument: " << error.what() << '\n';
    printUsage(argv[0]);
    return 2;
  }
  if (has_lat != has_lon) {
    std::cerr << "--origin-lat and --origin-lon must be given together\n";
    return 2;
  }
  if (has_lat) {
    options.origin_set = true;
  }
  if (positional.size() < 2) {
    printUsage(argv[0]);
    return 2;
  }

  std::vector<mf::MapFileFormat> formats;
  for (std::size_t i = 1; i < positional.size(); ++i) {
    const mf::ParsedFormats parsed = mf::parseMapFileFormats(lowerExtension(positional[i]));
    if (parsed.formats.size() != 1) {
      std::cerr << "output " << positional[i] << " must end in .las, .laz or .ply\n";
      return 2;
    }
    formats.push_back(parsed.formats.front());
  }

  const std::string & input_path = positional.front();
  const std::string input_ext = lowerExtension(input_path);
  pcl::PointCloud<pcl::PointXYZI> cloud;
  int load_status = -1;
  if (input_ext == "pcd") {
    load_status = pcl::io::loadPCDFile(input_path, cloud);
  } else if (input_ext == "ply") {
    load_status = pcl::io::loadPLYFile(input_path, cloud);
  } else {
    std::cerr << "input " << input_path << " must be a .pcd or .ply file\n";
    return 2;
  }
  if (load_status != 0) {
    std::cerr << "failed to load " << input_path << '\n';
    return 1;
  }

  const mf::PointAt point_at = [&cloud](std::size_t i) {
      const pcl::PointXYZI & p = cloud.points[i];
      return mf::XyziPoint{p.x, p.y, p.z, p.intensity};
    };
  int status = 0;
  for (std::size_t i = 0; i < formats.size(); ++i) {
    const std::string & output_path = positional[i + 1];
    const mf::EncodeResult encoded = mf::encode(formats[i], cloud.size(), point_at, options);
    if (!encoded.ok) {
      std::cerr << "cannot write " << output_path << ": " << encoded.error << '\n';
      status = 1;
      continue;
    }
    std::ofstream out(output_path, std::ios::binary | std::ios::trunc);
    out.write(encoded.bytes.data(), static_cast<std::streamsize>(encoded.bytes.size()));
    if (!out) {
      std::cerr << "cannot write " << output_path << '\n';
      status = 1;
      continue;
    }
    std::cout << output_path << ": " << encoded.points_written << " points (" <<
      mf::formatName(formats[i]) << ")\n";
  }
  return status;
}
