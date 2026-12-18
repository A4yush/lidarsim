// dataset.h - reading recorded frames from disk (the "lidarsim dataset" folder format)
//
// A dataset folder can come from lidarsim's own demo, from the LidarSim Unreal Engine 5 plugin, or from any
// other tool that writes the same files (see DOCS.md, "Dataset format"):
//
//   dataset.txt            key value lines: format, version, rate_hz, coordinates, ego_instance (optional file)
//   poses.csv              frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg   (sensor_id 0 = ego/receiver)
//   gt_boxes.csv           frame,instance,name,class,cx,cy,cz,length,width,height,yaw_deg
//   frame_NNNN_<name>.ply  one cloud per frame and sensor, WORLD frame, metres, x forward, y left, z up
//
#pragma once
#include <string>
#include <vector>

#include "lidar.h"
#include "v2x.h"

namespace lidarsim {

// Everything known about one frame: one pose and one cloud per sensor (index 0 = ego) and the objects
// that can be detected (the ego vehicle itself excluded).
struct FrameData {
    int frame = 0;
    float time = 0;
    std::vector<std::string> names;
    std::vector<Pose> poses;
    std::vector<std::vector<Point>> clouds;
    std::vector<ObjectInfo> objects;
};

struct Dataset {
    float rateHz = 10.0f;        // frames per second (used to convert bytes per frame into Mbit/s)
    int egoInstance = -1;        // instance id of the ego vehicle (excluded from the objects), -1 = unknown
    std::string source;          // free text from dataset.txt ("lidarsim demo", "unreal", ...)
    std::vector<FrameData> frames;
};

// Reads a PLY file (binary little endian or ASCII). Recognised vertex properties: x y z intensity sensor
// label instance (any numeric type); others are skipped. Missing ones get defaults (intensity 0,
// sensor = defaultSensor, label 0, instance -1). Fills Point::world; local/range/time are left zero.
std::vector<Point> readPLY(const std::string& path, int defaultSensor = 0);

// Loads a dataset folder. maxFrames <= 0 loads every frame. Throws std::runtime_error with a readable
// message when something is missing or inconsistent.
Dataset loadDataset(const std::string& dir, int maxFrames = 0);

}  // namespace lidarsim
