#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <cstdlib>
#include <string>

using namespace std;

const int W = 800;
const int H = 600;

struct Color {
    unsigned char r, g, b;
};

struct Vec3 {
    double x, y, z;
};

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }

double dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross(Vec3 a, Vec3 b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

Vec3 normalize(Vec3 v) {
    double len = sqrt(dot(v, v));
    if (len == 0) return {0, 0, 0};
    return {v.x / len, v.y / len, v.z / len};
}

Vec3 rotate(Vec3 p, Vec3 axis, double angle) {
    axis = normalize(axis);
    double c = cos(angle);
    double s = sin(angle);
    return p * c + cross(axis, p) * s + axis * dot(axis, p) * (1 - c);
}

class Image {
    vector<Color> pixels;
public:
    Image() {
        pixels.resize(W * H, {0, 0, 0});
    }

    void clear() {
        fill(pixels.begin(), pixels.end(), Color{0, 0, 0});
    }

    void set(int x, int y, Color c) {
        if (x >= 0 && x < W && y >= 0 && y < H) {
            pixels[y * W + x] = c;
        }
    }

    void save(const string& path) {
        ofstream f(path);
        f << "P3\n" << W << " " << H << "\n255\n";
        for (const auto& p : pixels) {
            f << (int)p.r << " " << (int)p.g << " " << (int)p.b << " ";
        }
        f << "\n";
    }
};

void draw_line(Image& img, int x0, int y0, int x1, int y1, Color c) {
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int sx = x0 < x1 ? 1 : -1;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;

    while (true) {
        img.set(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

vector<Vec3> cube_verts = {
    {-100, -100, -100}, {100, -100, -100}, {100, 100, -100}, {-100, 100, -100},
    {-100, -100,  100}, {100, -100,  100}, {100, 100,  100}, {-100, 100,  100}
};

vector<vector<int>> faces = {
    {0, 3, 2, 1},
    {4, 5, 6, 7},
    {0, 1, 5, 4},
    {1, 2, 6, 5},
    {2, 3, 7, 6},
    {3, 0, 4, 7}
};

struct Point2D { int x, y; };

Point2D proj_par(Vec3 p) {
    return { (int)(p.x + W / 2), (int)(-p.y + H / 2) };
}

Point2D proj_persp(Vec3 p, double k) {
    double f = (abs(k - p.z) > 1e-5) ? k / (k - p.z) : 1.0;
    return { (int)(p.x * f + W / 2), (int)(-p.y * f + H / 2) };
}

bool visible(const vector<Vec3>& v, const vector<int>& f, double k, bool persp) {
    Vec3 n = cross(v[f[1]] - v[f[0]], v[f[2]] - v[f[0]]);
    Vec3 view;
    if (persp) {
        Vec3 center = (v[f[0]] + v[f[2]]) * 0.5;
        view = Vec3{0, 0, k} - center;
    } else {
        view = {0, 0, 1};
    }
    return dot(n, view) > 0;
}

void render(Image& img, const vector<Vec3>& v, double k, bool persp, bool cull) {
    img.clear();
    for (const auto& f : faces) {
        if (cull && !visible(v, f, k, persp)) continue;
        for (int i = 0; i < 4; ++i) {
            Point2D p1, p2;
            if (persp) {
                p1 = proj_persp(v[f[i]], k);
                p2 = proj_persp(v[f[(i + 1) % 4]], k);
            } else {
                p1 = proj_par(v[f[i]]);
                p2 = proj_par(v[f[(i + 1) % 4]]);
            }
            draw_line(img, p1.x, p1.y, p2.x, p2.y, cull ? Color{0, 255, 0} : Color{255, 255, 255});
        }
    }
}

int main() {
    system("mkdir -p lab5_out/anim_parallel");
    system("mkdir -p lab5_out/anim_perspective");

    Vec3 axis = {1, 1, 0};
    double k = 500.0;
    double angle = 0.5;

    vector<Vec3> sv;
    for (auto v : cube_verts) sv.push_back(rotate(v, axis, angle));

    Image img;
    render(img, sv, k, false, false);
    img.save("lab5_out/1_parallel.ppm");

    render(img, sv, k, true, false);
    img.save("lab5_out/2_perspective.ppm");

    render(img, sv, k, true, true);
    img.save("lab5_out/3_culling.ppm");

    for (int i = 0; i < 60; ++i) {
        double a = i * (2 * M_PI / 60);
        vector<Vec3> fv;
        for (auto v : cube_verts) fv.push_back(rotate(v, axis, a));

        render(img, fv, k, false, false);
        img.save("lab5_out/anim_parallel/" + to_string(i) + ".ppm");

        render(img, fv, k, true, true);
        img.save("lab5_out/anim_perspective/" + to_string(i) + ".ppm");
    }

    return 0;
}