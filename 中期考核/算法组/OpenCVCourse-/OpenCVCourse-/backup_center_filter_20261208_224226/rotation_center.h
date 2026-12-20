#pragma once
#include <opencv2/opencv.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

// 按你的算法：找同色盘心 -> 遍历每个盘心 -> 检查到其余所有盘心是否等距。
// 成功返回旋转中心像素坐标，失败返回 Point(-1,-1)。
// marked 为标记后的图像；输入 frame 保持原样。
// 黄色小点=检测到的所有盘心，青色十字=唯一满足等距条件的旋转中心。
// distanceThreshold 的单位是像素，比较 max(距离)-min(距离)。
// 不使用霍夫圆、历史帧预测或裁判数据，也不发送角度。
inline cv::Point detectRotationCenter(
    const cv::Mat& frame,
    cv::Mat& marked,
    double distanceThreshold = 12.0,
    cv::Scalar hsvLow = cv::Scalar(0, 0, 30),
    cv::Scalar hsvHigh = cv::Scalar(179, 60, 55),
    double minArea = 100.0,
    double minCircularity = 0.65,
    int minOtherDisks = 3,
    std::vector<cv::Point2f>* detectedCenters = nullptr,
    bool recoverOverlappingDisks = false)
{
    if (detectedCenters) detectedCenters->clear();
    marked = frame.clone();
    const cv::Point invalid(-1, -1);
    if (frame.empty() || frame.type() != CV_8UC3 ||
        !std::isfinite(distanceThreshold) || distanceThreshold < 0.0 ||
        !std::isfinite(minArea) || minArea < 0.0 ||
        !std::isfinite(minCircularity) || minCircularity < 0.0 || minCircularity > 1.0 ||
        minOtherDisks < 3)
        return invalid;

    // 1. 用你指定的 HSV 颜色范围提取盘。
    cv::Mat hsv, mask;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, hsvLow, hsvHigh, mask);
    if (recoverOverlappingDisks) {
        // 中心轴和灯盘可能偏灰，相机采集的暗色外盘则可能偏蓝。
        cv::Mat neutralDisks;
        cv::inRange(hsv, cv::Scalar(0, 0, 25), cv::Scalar(179, 100, 85), neutralDisks);
        cv::bitwise_or(mask, neutralDisks, mask);
    }
    // 合并同一盘边缘由抗锯齿造成的微小裂缝，减少外轮廓锯齿对圆度的影响。
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3,3)));

    // 只取外轮廓：盘里面的黑色灯条形成的孔洞不会被当作新盘。
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<cv::Point2f> centers;
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const auto& contour = contours[i];
        const double area = cv::contourArea(contour);
        if (area < minArea) continue;
        const double perimeter = cv::arcLength(contour, true);
        if (perimeter <= 0.0) continue;
        const double circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        const cv::Rect bounds = cv::boundingRect(contour);
        const bool clipped = bounds.x == 0 || bounds.y == 0 ||
                             bounds.br().x == frame.cols || bounds.br().y == frame.rows;
        if (circularity < minCircularity || (recoverOverlappingDisks && clipped)) {
            if (!recoverOverlappingDisks || area > 0.4 * frame.total()) continue;
            // 填满外轮廓，避免灯条孔洞把单个盘拆开。距离变换的峰值为盘内离边沿最远的位置。
            cv::Mat filled = cv::Mat::zeros(bounds.height + 2, bounds.width + 2, CV_8UC1);
            cv::drawContours(filled, contours, static_cast<int>(i), cv::Scalar(255),
                             cv::FILLED, cv::LINE_8, cv::noArray(), 0,
                             cv::Point(1, 1) - bounds.tl());
            cv::Mat distances;
            cv::distanceTransform(filled, distances, cv::DIST_L2, cv::DIST_MASK_5);
            double largestRadius = 0.0;
            cv::minMaxLoc(distances, nullptr, &largestRadius);
            const double minRadius = std::max(std::sqrt(minArea / CV_PI), 0.70 * largestRadius);
            for (int peak = 0; peak < 6; ++peak) {
                double radius;
                cv::Point local;
                cv::minMaxLoc(distances, nullptr, &radius, nullptr, &local);
                if (radius < std::max(3.0, minRadius)) break;
                const cv::Point p = local + bounds.tl() - cv::Point(1, 1);
                const int borderDistance = std::min({p.x, p.y, frame.cols - 1 - p.x, frame.rows - 1 - p.y});
                if (borderDistance > radius + 1.0) {
                    centers.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
                }
                cv::circle(distances, local, cvCeil(1.65 * radius), cv::Scalar(0), cv::FILLED);
            }
            continue;
        }
        const cv::Moments m = cv::moments(contour);
        if (m.m00 <= 0.0) continue;
        centers.emplace_back(static_cast<float>(m.m10 / m.m00),
                             static_cast<float>(m.m01 / m.m00));
    }
    if (detectedCenters) *detectedCenters = centers;
    for (const auto& p : centers)
        cv::circle(marked, cv::Point(cvRound(p.x),cvRound(p.y)),
                   3, cv::Scalar(0,255,255), cv::FILLED, cv::LINE_AA);

    // 至少 1 个中心盘 + minOtherDisks 个其他盘，默认总共至少 4 个盘。
    if (centers.size() < static_cast<std::size_t>(minOtherDisks) + 1) return invalid;

    // 2. 依次假设第 i 个盘是旋转中心，检查到其余“所有”盘的距离。
    int selected = -1;
    for (std::size_t i = 0; i < centers.size(); ++i) {
        double minDistance = std::numeric_limits<double>::infinity();
        double maxDistance = 0.0;
        for (std::size_t j = 0; j < centers.size(); ++j) {
            if (i == j) continue; // 不计算自己到自己的 0 距离
            const double distance = cv::norm(centers[i] - centers[j]);
            minDistance = std::min(minDistance, distance);
            maxDistance = std::max(maxDistance, distance);
        }
        // 所有距离中，最大值和最小值相差不超过阈值，就认为近似相等。
        if (minDistance > 1.0 && maxDistance - minDistance <= distanceThreshold) {
            // 多个盘都通过，说明阈值太宽或布局无法区分，不随意返回第一个。
            if (selected >= 0) return invalid;
            selected = static_cast<int>(i);
        }
    }
    if (selected < 0) return invalid;

    // 3. 返回唯一通过的盘心，并画出中心标记。
    const cv::Point center(cvRound(centers[selected].x), cvRound(centers[selected].y));
    cv::drawMarker(marked, center, cv::Scalar(255,180,0), cv::MARKER_CROSS, 22, 2, cv::LINE_AA);
    cv::circle(marked, center, 8, cv::Scalar(255,180,0), 2, cv::LINE_AA);
    cv::putText(marked, "rotation center", center + cv::Point(12,-12),
                cv::FONT_HERSHEY_SIMPLEX, .5, cv::Scalar(255,180,0), 1, cv::LINE_AA);
    return center;
}
