/**
* @file         tofbf.hpp
 * @brief        Time-of-Flight Beamforming Filter - Standalone Version
 **/

#ifndef __TOFBF_H_
#define __TOFBF_H_

#include <stdint.h>
#include <vector>

namespace ldlidar {

// Forward declaration
struct PointData;

class Tofbf {
  private:
    const int CONFIDENCE_LOW = 15;
    const int CONFIDENCE_SINGLE = 220;
    const int SCAN_FRE = 4500;
    double curr_speed;

    Tofbf() = delete;
    Tofbf(const Tofbf&) = delete;
    Tofbf& operator=(const Tofbf&) = delete;

  public:
    Tofbf(int speed);
    ~Tofbf();
    std::vector<PointData> NearFilter(const std::vector<PointData>& tmp) const;
};

}  // namespace ldlidar

#endif