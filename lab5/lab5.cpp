#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <algorithm>
#include <string>
#include <cstdlib>

using namespace std;

const int W = 800;
const int H = 600;
const int FRAMES = 120;

unsigned char img[H][W][3];
double z_buffer[H][W];

struct Vec4 {
    double x, y, z, w;
};

struct Mat4 {
    double m[4][4];
};

struct Color {
    int r, g, b;
};

Vec4 operator*(const Mat4& A, const Vec4& v) {
    Vec4 res = {0, 0, 0, 0};
    res.x = A.m[0][0]*v.x + A.m[0][1]*v.y + A.m[0][2]*v.z + A.m[0][3]*v.w;
    res.y = A.m[1][0]*v.x + A.m[1][1]*v.y + A.m[1][2]*v.z + A.m[1][3]*v.w;
    res.z = A.m[2][0]*v.x + A.m[2][1]*v.y + A.m[2][2]*v.z + A.m[2][3]*v.w;
    res.w = A.m[3][0]*v.x + A.m[3][1]*v.y + A.m[3][2]*v.z + A.m[3][3]*v.w;
    return res;
}

Mat4 operator*(const Mat4& A, const Mat4& B) {
    Mat4 res = {{{0}}};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k)
                res.m[i][j] += A.m[i][k] * B.m[k][j];
    return res;
}

Mat4 identity() {
    Mat4 M = {{{0}}};
    for (int i = 0; i < 4; ++i) M.m[i][i] = 1.0;
    return M;
}

Mat4 translate(double x, double y, double z) {
    Mat4 M = identity();
    M.m[0][3] = x;
    M.m[1][3] = y;
    M.m[2][3] = z;
    return M;
}

Mat4 scale(double s) {
    Mat4 M = identity();
    M.m[0][0] = s; M.m[1][1] = s; M.m[2][2] = s;
    return M;
}

Mat4 rotate_axis(double x, double y, double z, double angle) {
    double len = sqrt(x*x + y*y + z*z);
    x /= len; y /= len; z /= len;
    double c = cos(angle);
    double s = sin(angle);
    double t = 1 - c;

    Mat4 M = {{{0}}};
    M.m[0][0] = c + x*x*t;    M.m[0][1] = x*y*t - z*s;  M.m[0][2] = x*z*t + y*s;
    M.m[1][0] = y*x*t + z*s;  M.m[1][1] = c + y*y*t;    M.m[1][2] = y*z*t - x*s;
    M.m[2][0] = z*x*t - y*s;  M.m[2][1] = z*y*t + x*s;  M.m[2][2] = c + z*z*t;
    M.m[3][3] = 1.0;
    return M;
}

Mat4 perspective_2point(double d) {
    Mat4 M = identity();
    M.m[3][0] = 1.0 / d;
    M.m[3][2] = 1.0 / d;
    return M;
}

Mat4 perspective_3point(double d) {
    Mat4 M = identity();
    M.m[3][0] = 1.0 / d;
    M.m[3][1] = 1.0 / d;
    M.m[3][2] = 1.0 / d;
    return M;
}

void clear_buffers() {
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            img[y][x][0] = 0;
            img[y][x][1] = 0;
            img[y][x][2] = 0;
            z_buffer[y][x] = 1e9;
        }
    }
}

void put_pixel(int x, int y, double z, Color c) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    if (z < z_buffer[y][x]) {
        z_buffer[y][x] = z;
        img[y][x][0] = c.r;
        img[y][x][1] = c.g;
        img[y][x][2] = c.b;
    }
}

void save_ppm(const string& name) {
    ofstream f(name);
    f << "P3\n" << W << " " << H << "\n255\n";
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
            f << (int)img[y][x][0] << " " << (int)img[y][x][1] << " " << (int)img[y][x][2] << "\n";
}

void draw_triangle(Vec4 p1, Vec4 p2, Vec4 p3, Color c) {
    int min_x = max(0, (int)floor(min({p1.x, p2.x, p3.x})));
    int max_x = min(W - 1, (int)ceil(max({p1.x, p2.x, p3.x})));
    int min_y = max(0, (int)floor(min({p1.y, p2.y, p3.y})));
    int max_y = min(H - 1, (int)ceil(max({p1.y, p2.y, p3.y})));

    double denom = (p2.y - p3.y) * (p1.x - p3.x) + (p3.x - p2.x) * (p1.y - p3.y);
    if (abs(denom) < 1e-6) return;

    for (int y = min_y; y <= max_y; ++y) {
        for (int x = min_x; x <= max_x; ++x) {
            double w1 = ((p2.y - p3.y) * (x - p3.x) + (p3.x - p2.x) * (y - p3.y)) / denom;
            double w2 = ((p3.y - p1.y) * (x - p3.x) + (p1.x - p3.x) * (y - p3.y)) / denom;
            double w3 = 1.0 - w1 - w2;

            if (w1 >= 0 && w2 >= 0 && w3 >= 0) {
                double z = w1 * p1.z + w2 * p2.z + w3 * p3.z;
                put_pixel(x, y, z, c);
            }
        }
    }
}

struct Face {
    int v[4];
    Color c;
};

vector<Vec4> get_cube() {
    return {
        {-1,-1,-1,1}, {1,-1,-1,1}, {1,1,-1,1}, {-1,1,-1,1},
        {-1,-1, 1,1}, {1,-1, 1,1}, {1,1, 1,1}, {-1,1, 1,1}
    };
}

vector<Face> get_faces() {
    return {
        {{0,1,2,3}, {255,0,0}},
        {{4,5,6,7}, {0,255,0}},
        {{0,1,5,4}, {0,0,255}},
        {{2,3,7,6}, {255,255,0}},
        {{1,2,6,5}, {0,255,255}},
        {{0,3,7,4}, {255,0,255}}
    };
}

int main() {
    system("mkdir -p lab5_frames");

    auto verts = get_cube();
    auto faces = get_faces();

    double radius = 250.0;
    
    Mat4 proj_obj1 = perspective_2point(800.0);
    Mat4 proj_obj2 = perspective_3point(800.0);

    for (int f = 0; f < FRAMES; ++f) {
        clear_buffers();
        double t = 2 * M_PI * f / FRAMES;

        Mat4 model1 = translate(radius * cos(t), 0, radius * sin(t)) * 
                      rotate_axis(1, 1, 0, t * 2) * 
                      scale(50);

        Mat4 model2 = translate(radius * cos(t + M_PI), 0, radius * sin(t + M_PI)) * 
                      rotate_axis(0, 1, 1, -t * 2) * 
                      scale(50);

        for (int obj = 0; obj < 2; ++obj) {
            Mat4 MVP;
            if (obj == 0) MVP = proj_obj1 * model1;
            else          MVP = proj_obj2 * model2;

            for (const auto& face : faces) {
                Vec4 v[4];
                for(int i = 0; i < 4; ++i) {
                    v[i] = MVP * verts[face.v[i]];
                    
                    if(abs(v[i].w) > 1e-5) {
                        v[i].x /= v[i].w;
                        v[i].y /= v[i].w;
                        v[i].z /= v[i].w;
                    }
                    
                    v[i].x = v[i].x + W / 2;
                    v[i].y = H / 2 - v[i].y;
                }

                draw_triangle(v[0], v[1], v[2], face.c);
                draw_triangle(v[0], v[2], v[3], face.c);
            }
        }
        
        save_ppm("lab5_frames/" + to_string(f) + ".ppm");
    }

    return 0;
}