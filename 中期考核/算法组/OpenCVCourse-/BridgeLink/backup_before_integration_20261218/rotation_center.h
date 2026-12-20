#pragma once
#include <opencv2/opencv.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

// 按你的算法：找同色盘心 -> 遍历每个盘心 -> 检查到其余所有盘心是否等距。
// 成功返回旋转中心像素坐标，失败返回 Point(-1,-1)。
// marked 为标记后的图像；输入 frame 保持原样。
// 黄色小点=参与显示的盘心，青色十字=旋转中心。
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
    struct Disk { cv::Point2f center; double radius; };
    std::vector<Disk> disks;
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const auto& contour = contours[i];
        const double area = cv::contourArea(contour);
        if (area < minArea) continue;
        if (recoverOverlappingDisks) {
            // 长条黑边不能靠距离变换补成一串盘心。
            const auto size = cv::minAreaRect(contour).size;
            const float shortSide = std::min(size.width, size.height);
            const float longSide = std::max(size.width, size.height);
            if (shortSide <= 0.0f || longSide > 2.5f * shortSide) continue;
        }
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
                    disks.push_back({cv::Point2f(p), radius});
                }
                cv::circle(distances, local, cvCeil(1.65 * radius), cv::Scalar(0), cv::FILLED);
            }
            continue;
        }
        const cv::Moments m = cv::moments(contour);
        if (m.m00 <= 0.0) continue;
        disks.push_back({cv::Point2f(static_cast<float>(m.m10 / m.m00),
                                    static_cast<float>(m.m01 / m.m00)),
                         std::sqrt(area / CV_PI)});
    }

    const auto required = static_cast<std::size_t>(minOtherDisks);
    if (recoverOverlappingDisks && disks.size() > required) {
        // 按本帧盘的典型尺寸过滤支架脚和小反光，兼容相机远近变化。
        std::vector<double> radii;
        for (const auto& disk : disks) radii.push_back(disk.radius);
        auto middle = radii.begin() + radii.size() / 2;
        std::nth_element(radii.begin(), middle, radii.end());
        const double median = *middle;
        disks.erase(std::remove_if(disks.begin(), disks.end(), [median](const Disk& disk) {
            return disk.radius < 0.50 * median || disk.radius > 1.85 * median;
        }), disks.end());
    }

    // 2. 依次假设第 i 个盘是旋转中心，检查到其余“所有”盘的距离。
    int selected = -1;
    bool ambiguous = false;
    std::vector<std::size_t> ringDisks;
    for (std::size_t i = 0; disks.size() > required && i < disks.size(); ++i) {
        double minDistance = std::numeric_limits<double>::infinity();
        double maxDistance = 0.0;
        for (std::size_t j = 0; j < disks.size(); ++j) {
            if (i == j) continue; // 不计算自己到自己的 0 距离
            const double distance = cv::norm(disks[i].center - disks[j].center);
            minDistance = std::min(minDistance, distance);
            maxDistance = std::max(maxDistance, distance);
        }
        // 所有距离中，最大值和最小值相差不超过阈值，就认为近似相等。
        if (minDistance > 1.0 && maxDistance - minDistance <= distanceThreshold) {
            // 多个盘都通过，说明阈值太宽或布局无法区分，不随意返回第一个。
            if (selected >= 0) { ambiguous = true; break; }
            selected = static_cast<int>(i);
        }
    }
    if (ambiguous) selected = -1;

    if (selected < 0 && recoverOverlappingDisks) {
        // 同色杂点仍有可能混进来。仅在至少四个盘围绕某个中心时，
        // 允许忽略圈外点。容差随图像里轨道半径适度放宽，以适应斜视。
        struct Neighbor { std::size_t index; double distance, angle; };
        const std::size_t minRingDisks = std::max<std::size_t>(4, required);
        double bestSpread = std::numeric_limits<double>::infinity();
        ambiguous = false;
        for (std::size_t i = 0; disks.size() > minRingDisks && i < disks.size(); ++i) {
            std::vector<Neighbor> neighbors;
            for (std::size_t j = 0; j < disks.size(); ++j) {
                if (i == j) continue;
                const auto offset = disks[j].center - disks[i].center;
                const double distance = cv::norm(offset);
                if (distance < 2.2 * disks[j].radius || distance > 5.5 * disks[j].radius) continue;
                neighbors.push_back({j, distance, std::atan2(offset.y, offset.x)});
            }
            std::sort(neighbors.begin(), neighbors.end(), [](const Neighbor& a, const Neighbor& b) {
                return a.distance < b.distance;
            });
            for (std::size_t start = 0; start < neighbors.size(); ++start) {
                const double radius = neighbors[start].distance;
                const double tolerance = std::max(distanceThreshold, 0.16 * radius);
                std::vector<std::size_t> group;
                std::vector<double> angles;
                double spread = 0.0;
                for (std::size_t k = start; k < neighbors.size(); ++k) {
                    const auto& n = neighbors[k];
                    if (n.distance - radius > tolerance) break;
                    // 粘连区域内重复提取的两个点不能算成两个方位。
                    if (std::any_of(angles.begin(), angles.end(), [&](double angle) {
                        return std::abs(std::remainder(n.angle - angle, 2 * CV_PI)) < 0.5;
                    })) continue;
                    group.push_back(n.index);
                    angles.push_back(n.angle);
                    spread = n.distance - radius;
                }
                if (group.size() < minRingDisks) continue;
                std::sort(angles.begin(), angles.end());
                double maxGap = angles.front() + 2 * CV_PI - angles.back();
                for (std::size_t j = 1; j < angles.size(); ++j)
                    maxGap = std::max(maxGap, angles[j] - angles[j-1]);
                if (maxGap > CV_PI + 0.1) continue;

                if (group.size() > ringDisks.size() ||
                    (group.size() == ringDisks.size() && spread + 2.0 < bestSpread)) {
                    selected = static_cast<int>(i);
                    ringDisks = std::move(group);
                    bestSpread = spread;
                    ambiguous = false;
                } else if (group.size() == ringDisks.size() && selected != static_cast<int>(i) &&
                           std::abs(spread - bestSpread) <= 2.0) {
                    ambiguous = true;
                }
            }
        }
        if (ambiguous) selected = -1;
    }

    for (std::size_t i = 0; i < disks.size(); ++i) {
        if (selected >= 0 && !ringDisks.empty() && i != static_cast<std::size_t>(selected) &&
            std::find(ringDisks.begin(), ringDisks.end(), i) == ringDisks.end()) continue;
        const auto& p = disks[i].center;
        if (detectedCenters) detectedCenters->push_back(p);
        cv::circle(marked, cv::Point(cvRound(p.x), cvRound(p.y)),
                   3, cv::Scalar(0,255,255), cv::FILLED, cv::LINE_AA);
    }
    if (selected < 0) return invalid;

    // 3. 返回唯一通过的盘心，并画出中心标记。
    const auto& p = disks[selected].center;
    const cv::Point center(cvRound(p.x), cvRound(p.y));
    cv::drawMarker(marked, center, cv::Scalar(255,180,0), cv::MARKER_CROSS, 22, 2, cv::LINE_AA);
    cv::circle(marked, center, 8, cv::Scalar(255,180,0), 2, cv::LINE_AA);
    cv::putText(marked, "rotation center", center + cv::Point(12,-12),
                cv::FONT_HERSHEY_SIMPLEX, .5, cv::Scalar(255,180,0), 1, cv::LINE_AA);
    return center;
}
