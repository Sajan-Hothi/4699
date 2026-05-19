
#ifndef ARUCO_H
#define ARUCO_H

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <vector>
#include <string>

struct MarkerInfo {
    int id;
    cv::Point2f center;
    float area;
};

class CAruco
{
public:
    CAruco();

    // Detect markers in frame, draw overlays, return detected marker info
    std::vector<MarkerInfo> detect(cv::Mat& frame);

    // Convenience: was any marker with this ID visible in the last detect() call?
    bool seen(int id) const;

private:
    cv::aruco::ArucoDetector _detector;
    std::vector<MarkerInfo>  _last;

    cv::Point2f markerCenter(const std::vector<cv::Point2f>& corners) const;
    float       markerArea  (const std::vector<cv::Point2f>& corners) const;
    void        drawOverlay (cv::Mat& frame,
                             const std::vector<cv::Point2f>& corners,
                             int id) const;
};

#endif
