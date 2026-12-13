#pragma once

#include <cstdint>

constexpr int LIDAR_BINS = 180;

void start_lidar();
bool take_lidar_scan(uint16_t (&millimetres)[LIDAR_BINS]);
