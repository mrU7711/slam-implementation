#include "utils.h"
#include <random>

static std::mt19937 rng(42);

Mat eye(int n) { Mat I(n, Vec(n, 0)); for(int i=0;i<n;i++) I[i][i]=1; return I; }
Mat zeros(int r, int c) { return Mat(r, Vec(c, 0)); }

Mat matMul(const Mat& a, const Mat& b) {
    int n=a.size(),m=b[0].size(),k=b.size();
    Mat c(n,Vec(m,0));
    for(int i=0;i<n;i++) for(int j=0;j<m;j++) for(int p=0;p<k;p++) c[i][j]+=a[i][p]*b[p][j];
    return c;
}
Mat matAdd(const Mat& a, const Mat& b) {
    Mat c=a; for(size_t i=0;i<a.size();i++) for(size_t j=0;j<a[0].size();j++) c[i][j]+=b[i][j]; return c;
}
Mat transpose(const Mat& m) {
    Mat t(m[0].size(),Vec(m.size()));
    for(size_t i=0;i<m.size();i++) for(size_t j=0;j<m[0].size();j++) t[j][i]=m[i][j];
    return t;
}
Vec matVecMul(const Mat& m, const Vec& v) {
    Vec r(m.size(),0); for(size_t i=0;i<m.size();i++) for(size_t j=0;j<v.size();j++) r[i]+=m[i][j]*v[j]; return r;
}
Vec vecAdd(const Vec& a, const Vec& b) { Vec r(a.size()); for(size_t i=0;i<a.size();i++) r[i]=a[i]+b[i]; return r; }
Vec vecSub(const Vec& a, const Vec& b) { Vec r(a.size()); for(size_t i=0;i<a.size();i++) r[i]=a[i]-b[i]; return r; }
Mat scaleMatrix(const Mat& m, double s) { Mat r=m; for(auto& row:r) for(auto& v:row) v*=s; return r; }
double normalizeAngle(double a) { while(a>M_PI)a-=2*M_PI; while(a<-M_PI)a+=2*M_PI; return a; }
double randomGaussian(double mean, double std) { std::normal_distribution<double> d(mean,std); return d(rng); }

Mat invertMatrix(const Mat& m) {
    int n=m.size(); Mat aug(n,Vec(2*n,0));
    for(int i=0;i<n;i++){for(int j=0;j<n;j++)aug[i][j]=m[i][j]; aug[i][n+i]=1;}
    for(int i=0;i<n;i++){double p=aug[i][i]; if(std::abs(p)<1e-12){for(int k=i+1;k<n;k++)if(std::abs(aug[k][i])>1e-12){std::swap(aug[i],aug[k]);p=aug[i][i];break;}}
    for(int j=0;j<2*n;j++)aug[i][j]/=p; for(int k=0;k<n;k++){if(k==i)continue;double f=aug[k][i];for(int j=0;j<2*n;j++)aug[k][j]-=f*aug[i][j];}}
    Mat inv(n,Vec(n)); for(int i=0;i<n;i++)for(int j=0;j<n;j++)inv[i][j]=aug[i][n+j]; return inv;
}
