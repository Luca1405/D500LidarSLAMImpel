#ifndef SLAM_WRAPPER_HPP
#define SLAM_WRAPPER_HPP

#include "lipkg.hpp"
#include <vector>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <ctime>

// BreezySLAM C-API direkt verwenden
extern "C" {
#include "coreslam.h"
#include "random.h"
}

class SlamWrapper {
public:
    // Map-Größe in Pixeln und Metern (für Pi3 optimiert)
    static constexpr int MAP_SIZE_PIXELS = 512;
    static constexpr double MAP_SIZE_METERS = 20.0;
    static constexpr int SCAN_SIZE = 360;
    static constexpr double SCAN_RATE_HZ = 10.0;
    static constexpr int HOLE_WIDTH_MM = 600;

    SlamWrapper()
        : mapbytes_(new char[MAP_SIZE_PIXELS * MAP_SIZE_PIXELS])
        , scan_mm_(new int[SCAN_SIZE])
        , scan_angles_deg_(new float[SCAN_SIZE])
    {
        // Map initialisieren (alles auf "unbekannt")
        std::memset(mapbytes_, 127, MAP_SIZE_PIXELS * MAP_SIZE_PIXELS);

        // Winkel-Array initialisieren (0-359 Grad)
        for (int i = 0; i < SCAN_SIZE; i++) {
            scan_angles_deg_[i] = static_cast<float>(i);
        }

        // Position initialisieren (Mitte der Karte)
        position_.x_mm = 0;
        position_.y_mm = 0;
        position_.theta_degrees = 0;

        // Map initialisieren
        map_init(&map_, MAP_SIZE_PIXELS, MAP_SIZE_METERS);

        // Scan-Objekte initialisieren mit korrekter Signatur:
        // scan_init(scan_t*, span, size, scan_rate_hz, detection_angle_degrees,
        //           distance_no_detection_mm, detection_margin, offset_mm)
        scan_init(&scan_for_mapbuild_, 1, SCAN_SIZE, SCAN_RATE_HZ, 360.0, 8000.0, 0, 0.0);
        scan_init(&scan_for_distance_, 3, SCAN_SIZE, SCAN_RATE_HZ, 360.0, 8000.0, 0, 0.0);

        // Randomizer initialisieren für Monte Carlo Suche
        randomizer_ = random_new(static_cast<int>(time(nullptr)));

        firstScan_ = true;
    }

    ~SlamWrapper() {
        delete[] mapbytes_;
        delete[] scan_mm_;
        delete[] scan_angles_deg_;
        map_free(&map_);
        scan_free(&scan_for_mapbuild_);
        scan_free(&scan_for_distance_);
        random_free(randomizer_);
    }

    // Verarbeitet LiDAR-Scan und aktualisiert Position
    void processScan(const std::vector<ldlidar::PointData>& scanData) {
        // Konvertiere zu CoreSLAM Format (Distanzen in mm, 360 Werte)
        std::memset(scan_mm_, 0, SCAN_SIZE * sizeof(int));

        for (const auto& point : scanData) {
            int angleIndex = static_cast<int>(point.angle) % SCAN_SIZE;
            if (angleIndex >= 0 && angleIndex < SCAN_SIZE) {
                if (point.distance > scan_mm_[angleIndex]) {
                    scan_mm_[angleIndex] = static_cast<int>(point.distance);
                }
            }
        }

        // Scan-Objekte aktualisieren mit korrekter Signatur:
        // scan_update(scan_t*, float* angles_deg, int* distances_mm, int scan_size,
        //             double hole_width_mm, double velocities_dxy_mm, double velocities_dtheta_degrees)
        scan_update(&scan_for_mapbuild_, scan_angles_deg_, scan_mm_, SCAN_SIZE,
                    static_cast<double>(HOLE_WIDTH_MM), 0.0, 0.0);
        scan_update(&scan_for_distance_, scan_angles_deg_, scan_mm_, SCAN_SIZE,
                    static_cast<double>(HOLE_WIDTH_MM), 0.0, 0.0);

        if (firstScan_) {
            // Erster Scan: nur Karte initialisieren
            map_update(&map_, &scan_for_mapbuild_, position_, MAP_QUALITY, HOLE_WIDTH_MM);
            firstScan_ = false;
        } else {
            // Position schätzen mit Monte Carlo Suche
            // rmhc_position_search(start_pos, map, scan, sigma_xy_mm, sigma_theta_degrees,
            //                      max_search_iter, randomizer)
            position_ = rmhc_position_search(
                position_,
                &map_,
                &scan_for_distance_,
                SIGMA_XY_MM,
                SIGMA_THETA_DEGREES,
                MAX_SEARCH_ITER,
                randomizer_
            );

            // Karte aktualisieren
            map_update(&map_, &scan_for_mapbuild_, position_, MAP_QUALITY, HOLE_WIDTH_MM);
        }
    }

    // Getter für Position (in Metern)
    double getX() const { return position_.x_mm / 1000.0; }
    double getY() const { return position_.y_mm / 1000.0; }
    double getTheta() const { return position_.theta_degrees; }

    // Karte als Byte-Array abrufen (für Visualisierung/Navigation)
    unsigned char* getMap() {
        map_get(&map_, mapbytes_);
        return reinterpret_cast<unsigned char*>(mapbytes_);
    }

    int getMapSize() const { return MAP_SIZE_PIXELS; }

    // Prüft ob Position frei ist (für Navigation)
    bool isFree(double x_meters, double y_meters) const {
        double metersPerPixel = MAP_SIZE_METERS / MAP_SIZE_PIXELS;
        int px = static_cast<int>((x_meters / metersPerPixel) + MAP_SIZE_PIXELS / 2);
        int py = static_cast<int>((y_meters / metersPerPixel) + MAP_SIZE_PIXELS / 2);

        if (px < 0 || px >= MAP_SIZE_PIXELS || py < 0 || py >= MAP_SIZE_PIXELS)
            return false;

        return static_cast<unsigned char>(mapbytes_[py * MAP_SIZE_PIXELS + px]) < 100;
    }

private:
    // CoreSLAM Parameter
    static constexpr int MAP_QUALITY = 50;
    static constexpr double SIGMA_XY_MM = 100.0;
    static constexpr double SIGMA_THETA_DEGREES = 20.0;
    static constexpr int MAX_SEARCH_ITER = 1000;

    position_t position_;
    map_t map_;
    scan_t scan_for_mapbuild_;
    scan_t scan_for_distance_;

    char* mapbytes_;
    int* scan_mm_;
    float* scan_angles_deg_;
    void* randomizer_;
    bool firstScan_;
};

#endif // SLAM_WRAPPER_HPP