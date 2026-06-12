#include <iostream>
#include <chrono>
#include <thread>
#include "cmd_interface_linux.hpp"
#include "slam_wrapper.hpp"
#include "lipkg.hpp"

bool isPathFree(SlamWrapper& slam, double targetX, double targetY) {
    unsigned char* map = slam.getMap();
    int mapSize = slam.getMapSize();

    // Konvertiere Zielposition zu Pixel-Koordinaten
    int px = static_cast<int>((targetX / 20.0 + 0.5) * mapSize);
    int py = static_cast<int>((targetY / 20.0 + 0.5) * mapSize);

    if (px < 0 || px >= mapSize || py < 0 || py >= mapSize)
        return false;

    // 0 = unbekannt, 127 = frei, 255 = belegt
    return map[py * mapSize + px] < 200;
}

int main() {
    // LiDAR initialisieren
    ldlidar::LiPkg lidar(ldlidar::UNITS::MILLIMETERS);
    CmdInterfaceLinux serial;

    std::string port = "COM7";
    if (!serial.Open(port)) {
        std::cerr << "Kann Port nicht öffnen: " << port << std::endl;
        return -1;
    }

    // SLAM initialisieren
    SlamWrapper slam;

    // Callback für serielle Daten
    serial.SetReadCallback([&lidar](const char* data, size_t len) {
        lidar.Parse(reinterpret_cast<const uint8_t*>(data), len);
    });

    std::cout << "SLAM gestartet. Drücke Ctrl+C zum Beenden." << std::endl;

    while (true) {
        // Versuche Pakete zu einem vollständigen Frame zusammenzusetzen
        if (lidar.IsPkgReady()) {
            lidar.AssemblePacket();
        }

        if (lidar.IsFrameReady()) {
            auto scanData = lidar.GetScanData();
            lidar.ResetFrameReady();

            // SLAM verarbeiten
            slam.processScan(scanData);

            // Position ausgeben
            std::cout << "Position: X=" << slam.getX()
                      << " Y=" << slam.getY()
                      << " Theta=" << slam.getTheta() << "°" << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    serial.Close();
    return 0;
}