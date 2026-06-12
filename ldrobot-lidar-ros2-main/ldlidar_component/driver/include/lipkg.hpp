/**
 * @file         lipkg.hpp
 * @brief        LiDAR Package Parser - Standalone Version (ohne ROS2)
 * @note         Basierend auf LDROBOT Code, modifiziert für Standalone-Nutzung
 **/

#ifndef __LIPKG_H
#define __LIPKG_H

#include <stdint.h>
#include <cmath>
#include <array>
#include <iostream>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ANGLE_TO_RADIAN(angle) ((angle) * M_PI / 180.0)

namespace ldlidar {

enum {
  PKG_HEADER = 0x54,
  PKG_VER_LEN = 0x2C,
  POINT_PER_PACK = 12,
};

typedef struct __attribute__((packed)) {
  uint16_t distance;
  uint8_t confidence;
} LidarPointStructDef;

typedef struct __attribute__((packed)) {
  uint8_t header;
  uint8_t ver_len;
  uint16_t speed;
  uint16_t start_angle;
  LidarPointStructDef point[POINT_PER_PACK];
  uint16_t end_angle;
  uint16_t timestamp;
  uint8_t crc8;
} LiDARFrameTypeDef;

struct PointData {
  float angle;        // Winkel in Grad
  uint16_t distance;  // Distanz (Einheit abhängig von UNITS)
  uint8_t confidence; // Konfidenzwert (0-255)
  double x;           // Kartesische X-Koordinate
  double y;           // Kartesische Y-Koordinate

  PointData(float angle, uint16_t distance, uint8_t confidence, double x = 0, double y = 0)
    : angle(angle), distance(distance), confidence(confidence), x(x), y(y) {}
  PointData() : angle(0), distance(0), confidence(0), x(0), y(0) {}

  friend std::ostream& operator<<(std::ostream& os, const PointData& data) {
    os << "Winkel: " << data.angle << "° Distanz: " << data.distance
       << " Konfidenz: " << (int)data.confidence;
    return os;
  }
};

enum class UNITS {
  MILLIMETERS,  // Rohdaten
  CENTIMETERS,  // /10
  METERS        // /1000
};

enum class ROTATION {
  CLOCKWISE,        // Im Uhrzeigersinn
  COUNTERCLOCKWISE  // Gegen den Uhrzeigersinn
};

class LiPkg {
public:
  LiPkg(UNITS unit = UNITS::MILLIMETERS, ROTATION rotVerse = ROTATION::COUNTERCLOCKWISE);

  // Getter-Methoden
  double GetSpeed(void);
  uint16_t GetTimestamp(void) { return mTimestamp; }
  bool IsPkgReady(void) { return mIsPkgReady; }
  bool IsFrameReady(void) { return mFrameReady; }
  void ResetFrameReady(void) { mFrameReady = false; }
  long GetErrorTimes(void) { return mErrorTimes; }

  // Daten-Methoden
  const std::array<PointData, POINT_PER_PACK>& GetPkgData(void);
  bool Parse(const uint8_t* data, long len);
  bool AssemblePacket();

  // Hauptmethode zum Abrufen der Scan-Daten
  std::vector<PointData> GetScanData() { return mLastFrame; }

private:
  void ProcessFrame(std::vector<PointData>& src);

  uint16_t mTimestamp;
  double mSpeed;
  std::vector<uint8_t> mDataTmp;
  long mErrorTimes;
  std::array<PointData, POINT_PER_PACK> mOnePkg;
  std::vector<PointData> mFrameTmp;
  std::vector<PointData> mLastFrame;
  bool mIsPkgReady;
  bool mFrameReady;
  double mUnitScale;
  ROTATION mRotVerse;
};

}  // namespace ldlidar

#endif