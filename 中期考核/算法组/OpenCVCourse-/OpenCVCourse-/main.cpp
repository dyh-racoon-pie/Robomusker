#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <vector>
#include <algorithm>
#include <Windows.h>
#include <conio.h>
#include <deque>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include "send.h"
#include <chrono>
#include <thread>
#include "shoot.h"

using namespace std;
using namespace cv;

deque<vector<Point>> rcd;
double nowx, nowy;
HANDLE hSerial = INVALID_HANDLE_VALUE;

struct points {
	int no; //编号
	int x;	//像素x
	int y;	//像素y
	vector<pair<int, double>> frds;	//和其他点的距离
	points(int a, int b, int c) {
		no = a;
		x = b;
		y = c;
	}
};
vector<points> lits, trgs; //代表闪光处，以及识别出靶子的中心点
vector<pair<int, double>>edge;
pair<int, int> stored_point[10000];
int tag[100], lited = 0;
vector<vector<int>>grp, srd(100, vector<int>{});
vector<vector<Point>> bazi;
vector<Point> dai;
Point finaltag[1000],ctr;

bool valid_pt(Point a) {
	return a == Point(0, 0) || a == Point(-1, -1);
}

void init() {
	bazi.clear();
	bazi.push_back({ Point(0, 0) });
	lited = 0;
	lits.clear(); trgs.clear();
	lits.push_back(points(0, 0, 0));
	edge.clear();
	grp = srd;
	memset(stored_point, 0, sizeof stored_point);
	memset(tag, 0, sizeof tag);

	fill(finaltag, finaltag + 1000, Point(0, 0));
}


int hmin, hmax, smin, smax, vmin, vmax;
Scalar low = Scalar(95, 150, 150);
Scalar top = Scalar(110, 255, 255);

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kCenterDeg = 90.0;
constexpr double YawSign = 1.0; // 方向反了就改 -1.0
bool lited_has = 0;



void color_clarrify(Mat);

inline double dist(points a, points b) {
	return sqrt(double((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)));
}

void srt(int i) {
	SetConsoleOutputCP(CP_UTF8);
	Point center(0, 0);
	for (int j = 0; j < 4; j++) {
		center.x += bazi[i][j].x;
		center.y += bazi[i][j].y;
	}
	center.x /= 4;
	center.y /= 4;
	// 按照极角排序，使四个点沿边界排列
	sort(bazi[i].begin(), bazi[i].end(),
		[center](Point a, Point b) {
			double angle1 = atan2(a.y - center.y, a.x - center.x);
			double angle2 = atan2(b.y - center.y, b.x - center.x);
			return angle1 < angle2;
		}
	);
}

void cal_trg_pt(vector<points>pts) {
	dai.clear();
	int etot = 0;//点连线的条数
	for (int i = 1; i < pts.size(); i++) {
		for (int j = i + 1; j < pts.size(); j++) {
			edge.push_back(make_pair(++etot, (double)dist(pts[i], pts[j])));
			stored_point[etot] = make_pair(pts[i].no, pts[j].no);
		}
	}
	if (edge.empty()) return;
	sort(edge.begin(), edge.end(), [](pair<int, double> a, pair<int, double> b) {return a.second < b.second; });
	double std_dis = edge[edge.size() - 1].second;
	//cout << edge.size() << endl;
	for (int i = 0; i < edge.size(); i++) {
		if (i > 1 && edge[i].second >= 3 * (edge[i - 1].second)) {
			std_dis = (edge[i - 1].second);
			break;
		}
		int m = stored_point[edge[i].first].first, n = stored_point[edge[i].first].second;
		//cout << m << ' ' << n << ' ' << edge[i].second << endl;
		if (tag[m] && !tag[n]) {
			tag[n] = tag[m];
			bazi[tag[m]].push_back(Point(lits[n].x, lits[n].y));
		}
		else if (tag[n] && !tag[m]) {
			tag[m] = tag[n];
			bazi[tag[n]].push_back(Point(lits[m].x, lits[m].y));
		}
		else if (!tag[m] && !tag[n]) {
			tag[m] = tag[n] = ++lited;
			bazi.push_back({ Point(lits[m].x,lits[m].y),Point(lits[n].x,lits[n].y) });
		}
		else if (tag[m] && tag[n] && tag[m] != tag[n]) {
			for (auto i : bazi[tag[n]]) {
				bazi[tag[m]].push_back(i);
			}
			bazi[tag[n]].clear();
			int ntg = tag[n];
			tag[n] = tag[m];
			for (int k = 1; k <= pts.size(); k++) {
				if (tag[k] == ntg)tag[k] = tag[m];
			}
		}
	}
	//cout << bazi.size() <<' '<<std_dis << endl;
	for (int i = 1; i < bazi.size(); i++) {
		//cout << bazi[i].size() << endl;
		if (bazi[i].size() == 4) {
			srt(i);
			Moments m = moments(bazi[i]);
			if (m.m00 == 0) {
				//cout << 0 << endl;
				continue;
			}
			int cx = static_cast<int>(m.m10 / m.m00);
			int cy = static_cast<int>(m.m01 / m.m00);
			//cout << cx << ' ' << cy << endl;
			finaltag[i] = Point(cx, cy);
		}
		else if (bazi[i].size() == 2) {
			int cx = bazi[i][0].x + bazi[i][1].x;
			int cy = bazi[i][0].y + bazi[i][1].y;
			finaltag[i] = Point(0, 0);
			dai.push_back(Point(cx / 2, cy / 2));
		}
	}
}
vector<Point> modify(vector<Point> lt, vector<Point> nw) {
	if (!lt.size())return nw;
	vector<Point> ok = {};
	for (auto i : nw) {
		for (auto j : lt) {
			if (dis(i, j) < 100) {
				ok.push_back(i);
				break;
			}
		}
	}
	return ok;
}
Mat get_status(const Mat img1, Scalar low, Scalar top) {
	SetConsoleOutputCP(CP_UTF8);
	Mat display = img1;
	init();
	Mat mask, img;
	int num = 0;
	cvtColor(img1, img, COLOR_BGR2HSV);
	inRange(img, low, top, mask);
	Mat kernel = getStructuringElement(MORPH_RECT, Size(5, 5));
	morphologyEx(mask, mask, MORPH_OPEN, kernel, Point(-1, -1), 1);
	morphologyEx(mask, mask, MORPH_CLOSE, kernel, Point(-1, -1), 1);
	vector<vector<Point>> contours, fnl;
	findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

	for (auto i : contours) {
		if (contourArea(i) < 25000 && contourArea(i) > 10) {
			Moments m = moments(i);
			// 防止除以零
			if (m.m00 == 0) {
				//cout << 0 << endl;
				continue;
			}
			// 计算中心点
			int cx = static_cast<int>(m.m10 / m.m00);
			int cy = static_cast<int>(m.m01 / m.m00);
			// 绘制中心点
			lits.push_back(points(++num, cx, cy));
		}
	}
	cal_trg_pt(lits);
	vector<Point> f, fi;
	for (auto i : finaltag) {
		if (i != Point(0, 0)) {
			f.push_back(i);
		}
	}
	for (auto i : f) {
		int cnt = 0;
		for (auto j : rcd) {
			for (auto k : j) {
				if (dis(i, k) < 100) {
					cnt++;
					break;
				}
			}
		}
		if (cnt >= 15)fi.push_back(i);
	}
	// 更新历史帧
	rcd.push_back(f);
	if (rcd.size() > 10) rcd.pop_front();
	// 中心检测使用原始 BGR 帧，识别标记统一画在 display 上。
	vector<Point2f> diskCenters;
	const Point center = detectRotationCenter(
		img, display, 18.0, cv::Scalar(0, 15, 50),	cv::Scalar(179, 40, 40),
		100.0, 0.65, 3, &diskCenters, true);
	for (const Point& target : rcd.back()) {
		cv::circle(display, target, 6, Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
	}
	for (const Point& target : dai) {
		cv::circle(display, target, 6, Scalar(0, 255, 0), cv::FILLED, cv::LINE_AA);
	}
	string status = "Disks: " + to_string(diskCenters.size());
	if (center.x >= 0) {
		if (rcd.back().size()) {
			status += " | Rotation: (" + to_string(compute_aim_angles(rcd.back()[0], ctr).first * kRadToDeg) + ", " + to_string(compute_aim_angles(rcd.back()[0], ctr).second * kRadToDeg) + ")";
			lited_has = true;
		}
			
		else {
			lited_has = 0;
			status += "|Target Not Found!";
		}
			
		// 让旋转中心十字在红色靶标之后绘制，避免中心标记被遮住。
		cv::drawMarker(display, center, Scalar(255, 180, 0),
			cv::MARKER_CROSS, 28, 2, cv::LINE_AA);
		ctr = center;
	} else {
		ctr = Point(-1, -1);
		status += " | Center not found";
	}
	int baseline = 0;
	const Size textSize = cv::getTextSize(status, cv::FONT_HERSHEY_SIMPLEX, 0.54, 1, &baseline);
	cv::rectangle(display, Point(5, 5), Point(textSize.width + 15, 25 + baseline),
		Scalar(28, 28, 28), cv::FILLED);
	cv::putText(display, status, Point(10, 24), cv::FONT_HERSHEY_SIMPLEX,
		0.54, Scalar(255, 255, 255), 1, cv::LINE_AA);
	return display;
}
void automode() {
	//VideoCapture cam(2);
	VideoCapture cam("C:\\Users\\86138\\Desktop\\32cece7519e6d0f9b94b3e71260258b5_raw.mp4");
	sendmeaage_set_port("COM3");
	int md;
	cam.set(CAP_PROP_FRAME_WIDTH, 640);
	cam.set(CAP_PROP_FRAME_HEIGHT, 480);
	cam.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M', 'J', 'P', 'G'));
	cam.set(CAP_PROP_FPS, 30);
	cam.set(CAP_PROP_BUFFERSIZE, 1);
	if (!cam.isOpened()) {
		cout << "[System] Cannot open camera 1." << endl;
		return;
	}
	rcd.clear();
	rcd.push_back({});
	system("cls");
	cout << "Press 1 to open camera mode. " << flush;
	cout << "Press ESC to enter automatic firing mode." << endl;
	if (!(cin >> md)) {
		cin.clear();
		return;
	}
	bool confirmed_target = 0;
	int cnt = 0;
	double addx = 0, addy = 0;//调整的平滑度的阈值
	cout << "Note: The launch program will only execute the automatic launch command after you have confirmed the launch status.\n" << endl;
	if (md == 1) {
		Mat img;
		Point center;
		while (1) {
			if (!cam.read(img) || img.empty()) {
				cout << "[Warning] No data received from the camera stream!" << endl;
				sendmeaage(200, 0);
				break;
			}
			const Mat display = get_status (img, low, top);
			cv::imshow("test", display);
			if (rcd.back().size() == 1) {
				if (valid_pt(ctr)) {
					continue;
				}
				pair<double, double> k(compute_aim_angles(mode1(rcd, ctr), ctr));
				nowx = k.first, nowy = k.second;
				if (confirmed_target) {
					if (cnt != 5) {
						++cnt;
						addx += nowx;addy += nowy;
					}
					else {
						cnt = 0;
						addx = addy = 0;
						//cout << k.first * kRadToDeg << endl;
						if (ctr.x != -1) {
							if (!sendmeaage(200, 90-k.first * kRadToDeg*2)){
								cout<<"[Warning] Failed to send message"<<endl;
							}
							else {
								cout << "[System] Successfully controlled the API " << endl;
							}
					}
				}


				}
			}
			else if (lited_has) {
				rcd.clear();
			}
			const int key = waitKey(5);
			if (key == 'q' || key == 'Q') {
				cv::destroyWindow("test");
				break;
			}
			if (key == 27) {
				confirmed_target = !confirmed_target;
				system("cls");
			}
		}
	}


}

void atmode2() {
	int k;
	while (1) {
		cout << "Enter the angle:";
		cin >> k;
		sendmeaage(200, k);
	}
}

// 原始YawLink桥接的输入适配：只把同一套视觉结果按帧差写成它原本认识的
// AIM_DELTA,<seq>,<dyaw_rad>,<dpitch_rad>,<t_ms> 标准输出。
// 仅当YAW_AIM_STREAM环境变量存在时启用；不打开串口、不直接发舵机命令，
// COM3和G指令全部由原来的桥接程序独占。原交互模式不经过这里。
int bridge_stream_mode() {
	constexpr const char* kSource =
		"C:\\Users\\86138\\Desktop\\32cece7519e6d0f9b94b3e71260258b5_raw.mp4";
	VideoCapture cam(kSource);
	if (!cam.isOpened()) {
		cerr << "[VisionBridgeSource] Cannot open video: " << kSource << endl;
		return 1;
	}
	const double fps = cam.get(CAP_PROP_FPS);
	const bool paced = std::isfinite(fps) && fps >= 1.0 && fps <= 240.0;
	cerr << std::fixed << std::setprecision(3)
		<< "[VisionBridgeSource] video=" << kSource
		<< " fps=" << fps << " pace=" << (paced ? "on" : "off") << endl;
	SetConsoleOutputCP(CP_UTF8);
	cout << std::fixed << std::setprecision(9);

	const auto start = std::chrono::steady_clock::now();
	double last_yaw = 0.0, last_pitch = 0.0;
	double min_yaw = std::numeric_limits<double>::infinity();
	double max_yaw = -std::numeric_limits<double>::infinity();
	std::uint64_t sequence = 0, valid_frames = 0;
	rcd.clear();
	rcd.push_back({});
	for (std::uint64_t frame_index = 0;; ++frame_index) {
		if (paced) {
			const auto due = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
				std::chrono::duration<double>(static_cast<double>(frame_index) / fps));
			std::this_thread::sleep_until(due);
		}
		Mat img;
		if (!cam.read(img) || img.empty()) break;
		(void)get_status(img, low, top);

		double yaw = 0.0, pitch = 0.0;
		bool valid = false;
		if (!rcd.empty() && rcd.back().size() == 1 && valid_target(ctr)) {
			const Point target = mode1(rcd, ctr);
			const auto angles = compute_aim_angles(target, ctr);
			if (valid_target(target) && valid_angle(angles)) {
				yaw = angles.first;
				pitch = angles.second;
				valid = true;
			}
		}
		double dyaw = 0.0, dpitch = 0.0;
		if (valid) {
			dyaw = yaw - last_yaw;
			dpitch = pitch - last_pitch;
			last_yaw = yaw;
			last_pitch = pitch;
			min_yaw = std::min(min_yaw, yaw);
			max_yaw = std::max(max_yaw, yaw);
			++valid_frames;
		}
		const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - start).count();
		// 原桥接逐条累加dyaw；丢靶时发0增量保持链路刷新，不改变累计角。
		cout << "AIM_DELTA," << sequence << ',' << dyaw << ',' << dpitch << ','
			<< elapsed_ms << '\n' << std::flush;
		++sequence;
	}
	cerr << "[VisionBridgeSource] frames=" << sequence << " valid=" << valid_frames;
	if (valid_frames > 0) {
		cerr << " yaw_range_deg=" << min_yaw * kRadToDeg << ".." << max_yaw * kRadToDeg;
	}
	cerr << endl;
	return sequence > 0 ? 0 : 1;
}

int main() {
	cout << "Welcome to Control Program!!!" << endl;
	cout << "Modes:" << endl;
	cout << "1.Automatically Firing Mode" << endl;
	cout << "2.Connection Verifition" << endl;
	if (std::getenv("YAW_AIM_STREAM") != nullptr && *std::getenv("YAW_AIM_STREAM")) {
		return bridge_stream_mode();
	}
	while (1) {
		if (_kbhit()) {
			int key = _getch();
			if (key == '1') automode();
			if (key == '2') atmode2();
			cout << key << endl;
		}
	}
	return 0;
}
void color_clarrify(Mat img = Mat()) { //本函数对亮灯处所处的环境可以进行检测，划定颜色
	VideoCapture webcam(0);
	Mat cam, mask;
	namedWindow("Conditions", (640, 200));
	createTrackbar("hmin", "Conditions", &hmin, 179);
	createTrackbar("hmax", "Conditions", &hmax, 179);
	createTrackbar("smin", "Conditions", &smin, 255);
	createTrackbar("smax", "Conditions", &smax, 255);
	createTrackbar("vmin", "Conditions", &vmin, 255);
	createTrackbar("vmax", "Conditions", &vmax, 255);
	while (true) {
		if (img.empty())webcam.read(cam);
		else cam = img;
		//flip(cam, cam, 1);
		//imshow("Origin", cam);
		cvtColor(cam, cam, COLOR_BGR2HSV);
		inRange(cam, Scalar(hmin, smin, vmin), Scalar(hmax, smax, vmax), mask);
		imshow("Id card Color", mask);
		waitKey(1);
	}
	return;
}
