#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <algorithm>
#include <string>

using namespace std;

const int W = 800;
const int H = 600;
const double TOLERANCE = 0.5;

struct Color {
    unsigned char r, g, b;
};

struct Point {
    double x, y;
};

Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point a, double k) { return {a.x * k, a.y * k}; }
Point operator/(Point a, double k) { return {a.x / k, a.y / k}; }

double dist(Point a, Point b) {
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2));
}

double point_line_dist(Point p, Point a, Point b) {
    double area = abs((b.x - a.x) * (a.y - p.y) - (a.x - p.x) * (b.y - a.y));
    double d = dist(a, b);
    if (d < 1e-5) return dist(p, a);
    return area / d;
}

class Image {
    vector<Color> pixels;
public:
    Image() {
        pixels.resize(W * H, {255, 255, 255});
    }

    void clear(Color c) {
        fill(pixels.begin(), pixels.end(), c);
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

void draw_poly(Image& img, const vector<Point>& p, Color c) {
    if (p.empty()) return;
    for (size_t i = 0; i < p.size(); ++i) {
        draw_line(img, round(p[i].x), round(p[i].y), 
                       round(p[(i + 1) % p.size()].x), round(p[(i + 1) % p.size()].y), c);
    }
}


Point intersect_lines(Point a1, Point a2, Point b1, Point b2) {
    double det = (a1.x - a2.x) * (b1.y - b2.y) - (a1.y - a2.y) * (b1.x - b2.x);
    if (abs(det) < 1e-9) return a1;
    double t = ((a1.x - b1.x) * (b1.y - b2.y) - (a1.y - b1.y) * (b1.x - b2.x)) / det;
    return {a1.x + t * (a2.x - a1.x), a1.y + t * (a2.y - a1.y)};
}

bool is_inside(Point p, Point edge_start, Point edge_end) {
    return (edge_end.x - edge_start.x) * (p.y - edge_start.y) - 
           (edge_end.y - edge_start.y) * (p.x - edge_start.x) >= 0;
}

void ensure_ccw(vector<Point>& p) {
    double area = 0;
    for (size_t i = 0; i < p.size(); ++i) {
        Point p1 = p[i];
        Point p2 = p[(i + 1) % p.size()];
        area += (p2.x - p1.x) * (p2.y + p1.y);
    }
    if (area > 0) {
        reverse(p.begin(), p.end());
    }
}

vector<Point> clip_poly(vector<Point> subject, vector<Point> clip) {
    ensure_ccw(clip);

    vector<Point> out = subject;
    for (size_t i = 0; i < clip.size(); ++i) {
        Point edge1 = clip[i];
        Point edge2 = clip[(i + 1) % clip.size()];
        vector<Point> input = out;
        out.clear();
        
        if (input.empty()) break;

        Point S = input.back();
        for (const auto& E : input) {
            if (is_inside(E, edge1, edge2)) {
                if (!is_inside(S, edge1, edge2)) {
                    out.push_back(intersect_lines(S, E, edge1, edge2));
                }
                out.push_back(E);
            } else if (is_inside(S, edge1, edge2)) {
                out.push_back(intersect_lines(S, E, edge1, edge2));
            }
            S = E;
        }
    }
    return out;
}

void fill_poly(Image& img, const vector<Point>& p, Color c) {
    if (p.size() < 3) return;
    int min_y = H, max_y = 0;
    for(auto v : p) {
        if(v.y < min_y) min_y = v.y;
        if(v.y > max_y) max_y = v.y;
    }
    for(int y = min_y; y <= max_y; ++y) {
        vector<int> nodes;
        for(size_t i = 0; i < p.size(); ++i) {
            Point p1 = p[i];
            Point p2 = p[(i + 1) % p.size()];
            if((p1.y < y && p2.y >= y) || (p2.y < y && p1.y >= y)) {
                nodes.push_back(p1.x + (y - p1.y) / (p2.y - p1.y) * (p2.x - p1.x));
            }
        }
        sort(nodes.begin(), nodes.end());
        for(size_t i = 0; i < nodes.size(); i += 2) {
            if(i+1 >= nodes.size()) break;
            draw_line(img, nodes[i], y, nodes[i + 1], y, c);
        }
    }
}

void test_intersection(string filename, vector<Point> subj, vector<Point> clip) {
    Image img;
    draw_poly(img, subj, {255, 0, 0});
    draw_poly(img, clip, {0, 0, 255});

    vector<Point> res = clip_poly(subj, clip);
    
    if(!res.empty()) {
        fill_poly(img, res, {0, 255, 0});
        draw_poly(img, res, {0, 100, 0});
    }
    img.save(filename);
}

void task1() {
    vector<Point> p1 = {{100, 100}, {400, 100}, {400, 400}, {100, 400}};
    vector<Point> p2 = {{250, 50}, {550, 250}, {250, 550}, {50, 250}};
    test_intersection("task1_normal.ppm", p1, p2);

    vector<Point> clip_cw = {{50, 250}, {250, 550}, {550, 250}, {250, 50}};
    test_intersection("task1_cw_clip.ppm", p1, clip_cw);

    vector<Point> line_poly = {{150, 250}, {500, 250}, {500, 250}};
    test_intersection("task1_degenerate.ppm", line_poly, p2);
}

Point bspline_point(Point p0, Point p1, Point p2, Point p3, double t) {
    double it = 1.0 - t;
    double b0 = it * it * it / 6.0;
    double b1 = (3 * t * t * t - 6 * t * t + 4) / 6.0;
    double b2 = (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6.0;
    double b3 = t * t * t / 6.0;
    
    return p0 * b0 + p1 * b1 + p2 * b2 + p3 * b3;
}

void draw_spline_recursive(Image& img, Point p0, Point p1, Point p2, Point p3, double t_start, double t_end) {
    Point start = bspline_point(p0, p1, p2, p3, t_start);
    Point end   = bspline_point(p0, p1, p2, p3, t_end);
    
    double t_mid = (t_start + t_end) / 2.0;
    Point mid = bspline_point(p0, p1, p2, p3, t_mid);

    if (point_line_dist(mid, start, end) < TOLERANCE) {
        draw_line(img, round(start.x), round(start.y), round(end.x), round(end.y), {255, 0, 0});
    } else {
        draw_spline_recursive(img, p0, p1, p2, p3, t_start, t_mid);
        draw_spline_recursive(img, p0, p1, p2, p3, t_mid, t_end);
    }
}

void task2() {
    Image img;
    vector<Point> raw_pts = {{100, 500}, {150, 100}, {400, 50}, {650, 200}, {700, 500}};
    
    vector<Point> pts;
    pts.push_back(raw_pts[0]);
    pts.push_back(raw_pts[0]);
    for(auto p : raw_pts) pts.push_back(p);
    pts.push_back(raw_pts.back());
    pts.push_back(raw_pts.back());

    for(size_t i = 0; i < raw_pts.size() - 1; ++i) {
        draw_line(img, raw_pts[i].x, raw_pts[i].y, raw_pts[i + 1].x, raw_pts[i + 1].y, {200, 200, 200});
        for(int dy = -2; dy <= 2; ++dy)
            for(int dx =- 2; dx <= 2; ++dx)
                img.set(raw_pts[i].x + dx, raw_pts[i].y + dy, {0, 0, 0});
    }

    for (size_t i = 0; i < pts.size() - 3; ++i) {
        draw_spline_recursive(img, pts[i], pts[i + 1], pts[i + 2], pts[i + 3], 0.0, 1.0);
    }
    img.save("spline.ppm");
}

void draw_hist(Image& img, int* hist, int x_offset, int y_offset, Color c) {
    int max_val = 0;
    for(int i = 0; i < 256; ++i) if (hist[i] > max_val) max_val = hist[i];

    for(int i = 0; i < 256; ++i) {
        int h = (hist[i] * 100) / max_val;
        draw_line(img, x_offset + i, y_offset, x_offset + i, y_offset - h, c);
    }
}

void task3() {
    Image img;
    for(int y = 0; y < 300; ++y) {
        for(int x = 0; x < W; ++x) {
            unsigned char r = x % 256;
            unsigned char g = y % 256;
            unsigned char b = (x + y) % 256;
            img.set(x, y, {r, g, b});
        }
    }

    int hY[256] = {0}, hCb[256] = {0}, hCr[256] = {0};
    for(int y = 0; y < 300; ++y) {
        for(int x = 0; x < W; ++x) {
            unsigned char r = x % 256;
            unsigned char g = y % 256;
            unsigned char b = (x + y) % 256;

            int Y  = 0.299 * r + 0.587 * g + 0.114 * b;
            int Cb = 128 - 0.1687 * r - 0.3313 * g + 0.5 * b;
            int Cr = 128 + 0.5 * r - 0.4187 * g - 0.0813 * b;

            if (Y < 0) Y = 0; if (Y > 255) Y = 255;
            if (Cb < 0) Cb = 0; if (Cb > 255) Cb = 255;
            if (Cr < 0) Cr = 0; if (Cr > 255) Cr = 255;

            ++hY[Y]; ++hCb[Cb]; ++hCr[Cr];
        }
    }
    draw_hist(img, hY,  50, 550, {100, 100, 100});
    draw_hist(img, hCb, 320, 550, {0, 0, 255});
    draw_hist(img, hCr, 590, 550, {255, 0, 0});
    img.save("hist.ppm");
}

int main() {
    task1();
    task2();
    task3();
    return 0;
}