
#include "Aruco.h"
#include <iostream>
#include <cmath>

// Marker IDs — update these once you know the actual IDs on your packages/bays
// You can print them from: docs.opencv.org/4.5.0/d5/dae/tutorial_aruco_detection.html
#define DICT_TYPE cv::aruco::DICT_6X6_250  // matches the warehouse setup

CAruco::CAruco()
{
    cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(DICT_TYPE);
    cv::aruco::DetectorParameters params = cv::aruco::DetectorParameters();
    _detector = cv::aruco::ArucoDetector(dict, params);
    std::cout << "ArUco detector initialised (DICT_6X6_250)\n";
}

// ---------- DETECT ----------
std::vector<MarkerInfo> CAruco::detect(cv::Mat& frame)
{
    _last.clear();
    if (frame.empty()) return _last;

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners, rejected;

    _detector.detectMarkers(frame, corners, ids, rejected);

    for (size_t i = 0; i < ids.size(); i++) {
        MarkerInfo info;
        info.id     = ids[i];
        info.center = markerCenter(corners[i]);
        info.area   = markerArea(corners[i]);
        _last.push_back(info);

        drawOverlay(frame, corners[i], ids[i]);
    }

    return _last;
}

bool CAruco::seen(int id) const
{
    for (const auto& m : _last)
        if (m.id == id) return true;
    return false;
}

// ---------- PRIVATE ----------
cv::Point2f CAruco::markerCenter(const std::vector<cv::Point2f>& corners) const
{
    cv::Point2f c(0, 0);
    for (const auto& pt : corners) c += pt;
    return c * (1.0f / corners.size());
}

// Shoelace formula for area of the 4-corner polygon
float CAruco::markerArea(const std::vector<cv::Point2f>& corners) const
{
    // corners ordered: TL, TR, BR, BL
    float area = 0;
    int n = (int)corners.size();
    for (int i = 0; i < n; i++) {
        const cv::Point2f& a = corners[i];
        const cv::Point2f& b = corners[(i + 1) % n];
        area += a.x * b.y - b.x * a.y;
    }
    return std::abs(area) / 2.0f;
}

void CAruco::drawOverlay(cv::Mat& frame,
                         const std::vector<cv::Point2f>& corners,
                         int id) const
{
    // Draw border
    for (int i = 0; i < 4; i++) {
        cv::line(frame,
                 corners[i],
                 corners[(i + 1) % 4],
                 cv::Scalar(0, 255, 0), 2);
    }

    // Highlight top-left corner in red so orientation is clear
    cv::circle(frame, corners[0], 5, cv::Scalar(0, 0, 255), -1);

    // Draw ID label above the marker
    cv::Point2f center = markerCenter(corners);
    std::string label  = "ID:" + std::to_string(id);
    cv::putText(frame, label,
                cv::Point(center.x - 20, center.y - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(0, 255, 255), 2);

    // Draw center dot
    cv::circle(frame, center, 4, cv::Scalar(255, 0, 255), -1);
}
