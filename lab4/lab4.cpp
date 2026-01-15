#include <iostream>
#include <vector>
#include <fstream>
#include <cmath>
#include <algorithm>

using namespace std;

const int W = 800;
const int H = 600;

struct Color {
    unsigned char r, g, b;
};

struct Point {
    double x, y;
};

Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
Point operator*(Point a, double k) { return {a.x * k, a.y * k}; }

double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
double cross_product(Point a, Point b) { return a.x * b.y - a.y * b.x; }

class Image {
    vector<Color> pixels;
public:
    Image() {
        pixels.resize(W * H, {255, 255, 255});
    }
    void set(int x, int y, Color c) {
        if (x >= 0 && x < W && y >= 0 && y < H) {
            pixels[y * W + x] = c;
        }
    }
    void clear(Color c) {
        fill(pixels.begin(), pixels.end(), c);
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

void draw_line(Image& img, Point p1, Point p2, Color c) {
    int x0 = (int)round(p1.x); int y0 = (int)round(p1.y);
    int x1 = (int)round(p2.x); int y1 = (int)round(p2.y);
    int dx = abs(x1 - x0); int dy = abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1; int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    while (true) {
        img.set(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx) { err += dx; y0 += sy; }
    }
}

void draw_poly_outline(Image& img, const vector<Point>& p, Color c) {
    for (size_t i = 0; i < p.size(); ++i) {
        draw_line(img, p[i], p[(i + 1) % p.size()], c);
    }
}

double point_line_dist(Point p, Point a, Point b) {
    double A = b.y - a.y;
    double B = a.x - b.x;
    double C = b.x * a.y - a.x * b.y;
    return fabs(A * p.x + B * p.y + C) / sqrt(A * A + B * B);
}

Point mid(Point p, Point q) { return (p + q) * 0.5; }

void draw_bezier(Image& img, Point p0, Point p1, Point p2, Point p3, Color c) {
    if (max(point_line_dist(p1, p0, p3), point_line_dist(p2, p0, p3)) < 1.0) {
        draw_line(img, p0, p3, c);
        return;
    }
    Point p01 = mid(p0, p1); Point p12 = mid(p1, p2); Point p23 = mid(p2, p3);
    Point p012 = mid(p01, p12); Point p123 = mid(p12, p23);
    Point p0123 = mid(p012, p123);
    draw_bezier(img, p0, p01, p012, p0123, c);
    draw_bezier(img, p0123, p123, p23, p3, c);
}

bool is_counter_clockwise(const vector<Point>& poly) {
    double area = 0;
    for (size_t i = 0; i < poly.size(); ++i) {
        Point p1 = poly[i];
        Point p2 = poly[(i + 1) % poly.size()];
        area += (p2.x - p1.x) * (p2.y + p1.y);
    }
    return area < 0; 
}

bool cyrus_beck(Point& p1, Point& p2, vector<Point> poly) {
    if (!is_counter_clockwise(poly)) {
        reverse(poly.begin(), poly.end());
    }

    double t0 = 0.0;
    double t1 = 1.0;
    Point D = p2 - p1;

    for (size_t i = 0; i < poly.size(); ++i) {
        Point edge_p1 = poly[i];
        Point edge_p2 = poly[(i + 1) % poly.size()];
        Point edge = edge_p2 - edge_p1;

        Point n = {edge.y, -edge.x}; 

        double numer = dot(n, edge_p1 - p1);
        double denom = dot(n, D);

        if (fabs(denom) < 1e-6) {
            if (numer > 0) return false; 
        } else {
            double t = numer / denom;
            if (denom > 0) {
                t0 = max(t0, t);
            } else {
                t1 = min(t1, t);
            }
        }
    }

    if (t0 > t1) return false;

    Point new_p1 = p1 + D * t0;
    Point new_p2 = p1 + D * t1;
    p1 = new_p1;
    p2 = new_p2;
    return true;
}

bool is_inside(Point p, Point edge_start, Point edge_end) {
    Point edge = edge_end - edge_start;
    Point vec_to_point = p - edge_start;
    return (edge.x * vec_to_point.y - edge.y * vec_to_point.x) >= 0;
}

Point intersect(Point p1, Point p2, Point edge_start, Point edge_end) {
    Point r = p2 - p1;
    Point s = edge_end - edge_start;
    double rxs = cross_product(r, s);
    double t = cross_product(edge_start - p1, s) / rxs;
    return p1 + r * t;
}

vector<Point> sutherland_hodgman(vector<Point> subject, vector<Point> clipper) {
    if (!is_counter_clockwise(clipper)) {
        reverse(clipper.begin(), clipper.end());
    }

    vector<Point> output = subject;

    for (size_t i = 0; i < clipper.size(); ++i) {
        Point edge_start = clipper[i];
        Point edge_end = clipper[(i + 1) % clipper.size()];
        
        vector<Point> input = output;
        output.clear();

        if (input.empty()) break;

        Point S = input.back();
        for (const auto& E : input) {
            if (is_inside(E, edge_start, edge_end)) {
                if (!is_inside(S, edge_start, edge_end)) {
                    output.push_back(intersect(S, E, edge_start, edge_end));
                }
                output.push_back(E);
            } else if (is_inside(S, edge_start, edge_end)) {
                output.push_back(intersect(S, E, edge_start, edge_end));
            }
            S = E;
        }
    }
    return output;
}

int main() {
    Image img;

    Point b0{100, 500}, b1{150, 50}, b2{650, 50}, b3{700, 500};
    draw_line(img, b0, b1, {200, 200, 200});
    draw_line(img, b1, b2, {200, 200, 200});
    draw_line(img, b2, b3, {200, 200, 200});
    draw_bezier(img, b0, b1, b2, b3, {0, 0, 0});
    img.save("bezier.ppm");

    img.clear({255, 255, 255});
    
    vector<Point> clip_poly = {{300, 100}, {500, 100}, {600, 300}, {400, 500}, {200, 300}};

    draw_poly_outline(img, clip_poly, {0, 0, 0});

    vector<pair<Point, Point>> lines = {
        {{100, 200}, {700, 400}},
        {{350, 200}, {450, 400}},
        {{100, 50},  {700, 50}},
        {{300, 50},  {400, 550}}, 
        {{150, 300}, {400, 300}}
    };

    for (auto L : lines) {
        draw_line(img, L.first, L.second, {255, 200, 200});
        if (cyrus_beck(L.first, L.second, clip_poly)) {
            draw_line(img, L.first, L.second, {0, 200, 0});
        }
    }
    img.save("cyrus_beck_lines.ppm");

    img.clear({255, 255, 255});
    draw_poly_outline(img, clip_poly, {0, 0, 0});

    vector<Point> subject_poly = {
        {150, 150}, {550, 150}, {350, 450} 
    };
    draw_poly_outline(img, subject_poly, {0, 0, 255});

    vector<Point> result_poly = sutherland_hodgman(subject_poly, clip_poly);
    
    draw_poly_outline(img, result_poly, {255, 0, 0});
    
    for(auto p : result_poly) {
        for(int dy = -2; dy <= 2; ++dy)
            for(int dx = -2; dx <= 2; ++dx)
                img.set(p.x + dx, p.y + dy, {255, 0, 0});
    }

    img.save("polygon_clip.ppm");

    return 0;
}