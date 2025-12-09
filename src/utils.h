#ifndef UTILS_H
#define UTILS_H
#include <vector>
#include <cmath>

using Vec = std::vector<double>;
using Mat = std::vector<std::vector<double>>;

Mat eye(int n);
Mat zeros(int r, int c);
Mat matMul(const Mat& a, const Mat& b);
Mat matAdd(const Mat& a, const Mat& b);
Mat transpose(const Mat& m);
Mat invertMatrix(const Mat& m);
Vec matVecMul(const Mat& m, const Vec& v);
Vec vecAdd(const Vec& a, const Vec& b);
Vec vecSub(const Vec& a, const Vec& b);
Mat scaleMatrix(const Mat& m, double s);
double normalizeAngle(double angle);
double randomGaussian(double mean, double std);
#endif
