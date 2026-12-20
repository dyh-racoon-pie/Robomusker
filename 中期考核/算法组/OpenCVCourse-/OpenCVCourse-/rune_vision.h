#pragma once
#include <opencv2/opencv.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>
#endif
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// 与 shoot.h 分开：本文件负责从图像中识别机关中心和两种靶状态。
namespace rune_vision {
struct Targets {
    std::vector<cv::Point> pending; // 四灯，红点
    std::vector<cv::Point> active;  // 两灯，绿点
    cv::Mat mask;
};
struct Bar { cv::Point2f p, direction; float length; };
inline cv::Point pixel(cv::Point2f p) { return {cvRound(p.x),cvRound(p.y)}; }

inline Targets detectTargets(const cv::Mat& image,
    cv::Scalar low=cv::Scalar(90,100,100), cv::Scalar high=cv::Scalar(135,255,255)) {
    Targets result;
    if (image.empty()) return result;
    cv::Mat hsv;
    cv::cvtColor(image,hsv,cv::COLOR_BGR2HSV);
    cv::inRange(hsv,low,high,result.mask);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(result.mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    std::vector<Bar> bars;
    for (const auto& c:contours) {
        double area=cv::contourArea(c);
        if (area<8 || area>image.total()*.02) continue;
        auto rect=cv::minAreaRect(c);
        float a=std::min(rect.size.width,rect.size.height),b=std::max(rect.size.width,rect.size.height);
        if (a<1 || b/a<1.25 || b/a>4.5) continue;
        auto m=cv::moments(c);
        if (m.m00<=0) continue;
        cv::Point2f box[4]; rect.points(box);
        auto d=box[1]-box[0];
        if (cv::norm(box[2]-box[1])>cv::norm(d)) d=box[2]-box[1];
        d*=static_cast<float>(1./cv::norm(d));
        bars.push_back({{static_cast<float>(m.m10/m.m00),static_cast<float>(m.m01/m.m00)},d,b});
    }
    std::sort(bars.begin(),bars.end(),[](const Bar& a,const Bar& b){return a.length>b.length;});
    if (bars.size()>24) bars.resize(24); // 限制组合数，避免大量背景噪点拖慢相机
    struct Quad { std::array<int,4> ids; cv::Point2f center; double score; };
    std::vector<Quad> quads;
    int n=static_cast<int>(bars.size());
    for(int a=0;a<n;++a) for(int b=a+1;b<n;++b)
    for(int c=b+1;c<n;++c) for(int d=c+1;d<n;++d) {
        std::array<int,4> ids{a,b,c,d}; cv::Point2f center(0,0);
        float scale=0;
        for(int i:ids) {center+=bars[i].p; scale+=bars[i].length;}
        center*=.25f; scale*=.25f;
        std::sort(ids.begin(),ids.end(),[&](int i,int j){
            auto p=bars[i].p-center,q=bars[j].p-center;
            return std::atan2(p.y,p.x)<std::atan2(q.y,q.x);
        });
        std::vector<cv::Point2f> points; std::array<double,4> sides{},radii{};
        bool orientation=true;
        for(int j=0;j<4;++j) {
            int i=ids[j],k=ids[(j+1)%4]; points.push_back(bars[i].p);
            sides[j]=cv::norm(bars[i].p-bars[k].p);
            radii[j]=cv::norm(bars[i].p-center);
            if (std::abs(bars[i].direction.dot(bars[k].direction))>.70) orientation=false;
        }
        auto s=std::minmax_element(sides.begin(),sides.end());
        auto r=std::minmax_element(radii.begin(),radii.end());
        double average=(sides[0]+sides[1]+sides[2]+sides[3])/4.;
        if (!orientation || !cv::isContourConvex(points) || *s.first<3 ||
            *s.second/ *s.first>1.6 || *r.first<1 || *r.second/ *r.first>1.5 ||
            average/scale<1.05 || average/scale>2.5) continue;
        quads.push_back({ids,center,*s.second/ *s.first});
    }
    std::sort(quads.begin(),quads.end(),[](const Quad&a,const Quad&b){return a.score<b.score;});
    std::vector<bool> used(bars.size(),false);
    for(const auto& q:quads) {
        bool free=true; for(int i:q.ids) if(used[i]) free=false;
        if(!free) continue;
        for(int i:q.ids) used[i]=true;
        result.pending.push_back(pixel(q.center));
    }
    struct Pair {int a,b; double score;}; std::vector<Pair> pairs;
    for(int i=0;i<n;++i) for(int j=i+1;j<n;++j) {
        if(used[i]||used[j]) continue;
        auto sep=bars[i].p-bars[j].p; double distance=cv::norm(sep);
        double length=(bars[i].length+bars[j].length)/2.;
        if(distance<1 || distance/length<1.7 || distance/length>3.2 ||
            std::abs(bars[i].direction.dot(bars[j].direction))<.88 ||
            std::abs(bars[i].direction.dot(sep)/distance)<.7) continue;
        pairs.push_back({i,j,std::abs(distance/length-2.4)});
    }
    std::sort(pairs.begin(),pairs.end(),[](const Pair&a,const Pair&b){return a.score<b.score;});
    for(const auto& p:pairs) if(!used[p.a]&&!used[p.b]) {
        used[p.a]=used[p.b]=true;
        result.active.push_back(pixel((bars[p.a].p+bars[p.b].p)*.5f));
    }
    return result;
}

class CenterDetector {
    cv::Point last_{-1,-1}; int misses_=0;
public:
    void reset() {last_={-1,-1}; misses_=0;}
    // 优先寻找被至少三个圆形靶盘包围的中心圆，避免把瞄准线附近靶盘当圆心。
    // 已锁定后允许短距离跟踪；检测失败返回 (-1,-1)，不把旧中心当作当前观测。
    cv::Point detect(const cv::Mat& image) {
        if(image.empty()) return {-1,-1};
        cv::Mat gray;
        cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
        cv::GaussianBlur(gray,gray,{7,7},1.5);
        std::vector<cv::Vec3f> raw;
        int minSide=std::min(image.cols,image.rows);
        cv::HoughCircles(gray,raw,cv::HOUGH_GRADIENT,1.0,
            std::max(12.,minSide*.035),100,24,6,std::max(12,minSide/5));
        // 多重边缘只保留一份圆候选。
        std::vector<cv::Vec3f> circles;
        for(auto c:raw) {
            bool duplicate=false;
            for(auto q:circles) if(std::hypot(c[0]-q[0],c[1]-q[1])<8) duplicate=true;
            if(!duplicate) circles.push_back(c);
            if(circles.size()==40) break;
        }
        cv::Point best(-1,-1); double bestScore=-1e9;
        for(std::size_t i=0;i<circles.size();++i) {
            auto c=circles[i]; std::vector<double> angles,distances;
            for(std::size_t j=0;j<circles.size();++j) if(i!=j) {
                auto q=circles[j]; double distance=std::hypot(q[0]-c[0],q[1]-c[1]);
                if(q[2]>c[2]*1.1 && distance/q[2]>2.0 && distance/q[2]<6.0) {
                    angles.push_back(std::atan2(q[1]-c[1],q[0]-c[0])); distances.push_back(distance);
                }
            }
            bool ring=false; double spread=1.;
            if(angles.size()>=3) {
                std::sort(angles.begin(),angles.end()); double maxGap=angles.front()+2*CV_PI-angles.back();
                for(std::size_t j=1;j<angles.size();++j) maxGap=std::max(maxGap,angles[j]-angles[j-1]);
                auto range=std::minmax_element(distances.begin(),distances.end());
                spread=*range.second / *range.first;
                ring=maxGap<CV_PI+.1 && spread<1.4;
            }
            cv::Point p(cvRound(c[0]),cvRound(c[1]));
            double movement=last_.x>=0?cv::norm(p-last_):1e9;
            if(!ring && movement>35) continue;
            double score=ring?100.+static_cast<double>(angles.size())*10.-spread*5.:0.;
            if(last_.x>=0) score-=movement*.2;
            if(score>bestScore) {bestScore=score; best=p;}
        }
        if(best.x>=0) {last_=best; misses_=0;}
        else if(++misses_>=5) reset();
        return best;
    }
};

inline cv::Mat annotate(const cv::Mat& image,const Targets& targets,cv::Point center) {
    cv::Mat view=image.clone();
    for(auto p:targets.pending) {
        cv::circle(view,p,6,{0,0,255},cv::FILLED,cv::LINE_AA);
        cv::putText(view,"pending",p+cv::Point(9,-8),cv::FONT_HERSHEY_SIMPLEX,.5,{0,0,255},1);
    }
    for(auto p:targets.active) {
        cv::circle(view,p,6,{0,255,0},cv::FILLED,cv::LINE_AA);
        cv::putText(view,"active",p+cv::Point(9,-8),cv::FONT_HERSHEY_SIMPLEX,.5,{0,255,0},1);
    }
    if(center.x>=0) {
        cv::drawMarker(view,center,{255,180,0},cv::MARKER_CROSS,20,2);
        cv::putText(view,"rotation center",center+cv::Point(10,-10),cv::FONT_HERSHEY_SIMPLEX,.5,{255,180,0},1);
    } else cv::putText(view,"rotation center not found",{12,25},cv::FONT_HERSHEY_SIMPLEX,.5,{0,180,255},1);
    return view;
}
} // namespace rune_vision
