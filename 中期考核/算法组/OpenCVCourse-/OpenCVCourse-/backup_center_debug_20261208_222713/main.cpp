#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/geometry/2d.hpp>
#include <iostream>
#include <vector>
#include <algorithm>
#include <Windows.h>
#include <conio.h>
#include <deque>
#include <cstdio>
#include <cstring>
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
Point finaltag[1000];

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
Scalar low = Scalar(90, 150, 150);
Scalar top = Scalar(108, 255, 255);

void color_clarrify(Mat);

inline double dist(points a, points b) {
	return sqrt(double((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)));
}

void srt(int i) {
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
			continue;
			int cx = bazi[i][0].x + bazi[i][1].x;
			int cy = bazi[i][0].y + bazi[i][1].y;
			finaltag[i] = Point(cx / 2, cy / 2);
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
void get_status(Mat img1, Scalar low, Scalar top) {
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
		if (contourArea(i) < 25000 && contourArea(i) > 20) {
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
	if (rcd.size() > 20) rcd.pop_front();
	// 在原始 BGR 画面上标记每组四条构成的四边形中心。
	// HSV 图像仅用于识别，不能直接作为 BGR 画面显示。
	Mat display = img1.clone();
	for (const Point& center : rcd.back()) {
		cv::circle(display, center, 6, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
	}
	cv::Point center = detectRotationCenter(display, display, 18.0);
	cv::circle(display, center, 6, cv::Scalar(0, 255, 0), cv::FILLED, cv::LINE_AA);
	cv::imshow("test", display);
}
void sendAngles(double angle_x, double angle_y) {
	angle_x = std::max(std::min(angle_x, 3.14 / 3), -3.14 / 3);
	angle_y = std::max(std::min(angle_y, 3.14 / 3), -3.14 / 3);

	char buf[64];

	sprintf_s(buf, "#X%.3fY%.3f", angle_x, angle_y);

	DWORD bytes = 0;
	if (hSerial != INVALID_HANDLE_VALUE)
		WriteFile(hSerial, buf, (DWORD)strlen(buf), &bytes, NULL);
	else
		cout << "SEND: " << buf << endl;
}
void automode() {
	VideoCapture cam(1);
	int md;
	cam.set(CAP_PROP_FRAME_WIDTH, 640);
	cam.set(CAP_PROP_FRAME_HEIGHT, 480);
	cam.set(CAP_PROP_FOURCC, VideoWriter::fourcc('M', 'J', 'P', 'G'));
	cam.set(CAP_PROP_FPS, 30);
	cam.set(CAP_PROP_BUFFERSIZE, 1);
	while (!cam.isOpened()) {
		cout << "[System] Out Camera Not Found!" << endl;
		Sleep(1000);
	}
	rcd.clear();
	rcd.push_back({});
	cin >> md;
	bool confirmed_target = 0;
	int cnt = 0;
	double addx = 0, addy = 0;//调整的平滑度的阈值
	cout << "Note: The Program will control the shoot machine if and only if you confirm the Target.\n" << endl;
	if (md == 1) {
		Mat img;
		Point center;
		while (1) {
			cam >> img;
			get_status(img, low, top);
			if (rcd.back().size() == 1) {
				pair<double, double> k(confirm_angle(mode1(rcd, center), center, nowx, nowy));
				nowx = k.first, nowy = k.second;
				if (confirmed_target) {
					if (cnt != 5) {
						++cnt;
						addx += nowx;addy += nowy;
					}
					else {
						cout << "Target detected!" << endl;
						cout << "[System] Rotate to(" << addx/cnt << ' ' << addy/cnt << ") " << endl;
						cnt = 0;
						addx = addy = 0;
						//sendAngles(k.first, k.second);
					}
				}


			}
			if (waitKey(5) == 27) {
				confirmed_target = !confirmed_target;
				system("cls");
				cout << "[Warning] Now the mode is " << confirmed_target << endl;
			}
		}
	}


}

/*
*
* 下面是角度和串口通信模块
*/
void initSerial(const char* port = "COM7") {
	hSerial = CreateFileA(port, GENERIC_WRITE, 0, 0, OPEN_EXISTING, 0, 0);
	if (hSerial == INVALID_HANDLE_VALUE) {
		cout << "[Warning] Serial open failed: " << port << endl;
	}
	else {
		DCB dcbSerialParams = { 0 };
		dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

		if (GetCommState(hSerial, &dcbSerialParams)) {
			dcbSerialParams.BaudRate = CBR_115200;
			dcbSerialParams.ByteSize = 8;
			dcbSerialParams.StopBits = ONESTOPBIT;
			dcbSerialParams.Parity = NOPARITY;
			SetCommState(hSerial, &dcbSerialParams);
		}

		// 【防卡死护盾机制：串口非阻塞超时配置】
		// Windows的 WriteFile 默认是无限阻塞的。如果单片机死机或者下位机接收缓存溢出，
		// C++ 的画面会彻底定格。增加这几行能保证哪怕串口出问题，画面也能保持 30 帧常亮！
		COMMTIMEOUTS timeouts = { 0 };
		timeouts.WriteTotalTimeoutConstant = 10;   // 写入最大等待 10ms，超了强制跳过不卡线程
		timeouts.WriteTotalTimeoutMultiplier = 0;
		SetCommTimeouts(hSerial, &timeouts);

		cout << "[Success] Serial opened: " << port << endl;
	}
}
int main() {
	SetConsoleOutputCP(CP_UTF8);
	SetConsoleCP(CP_UTF8);
	cout << "欢迎来到云台主控程序" << endl;
	cout << "我们提供下面几种操作模式:" << endl;
	cout << "1.自动打靶" << endl;
	cout << "2.手动打靶" << endl;
	while (1) {
		//get_status(img, low, top);
		if (_kbhit()) {
			int key = _getch();
			if (key == '1') automode();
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

