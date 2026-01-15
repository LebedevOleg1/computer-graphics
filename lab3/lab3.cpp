#include <iostream>
#include <vector>
#include <fstream>
#include <cmath>
#include <algorithm>
#include <string>

using namespace std;

const int W = 800;
const int H = 600;

struct Color {
    unsigned char r, g, b;
};

struct Point {
    double x, y;
};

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

void draw_line(Image& img, int x0, int y0, int x1, int y1, Color c) {
    int dx = abs(x1 - x0);
    int dy = abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    while (true) {
        img.set(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) {
            err -= dy;
            x0 += sx;
        }
        if (e2 < dx) {
            err += dx;
            y0 += sy;
        }
    }
}

void draw_poly_outline(Image& img, const vector<Point>& pts, Color c) {
    if (pts.empty()) return;
    for (size_t i = 0; i < pts.size(); ++i) {
        Point p1 = pts[i];
        Point p2 = pts[(i + 1) % pts.size()];
        draw_line(img, round(p1.x), round(p1.y), round(p2.x), round(p2.y), c);
    }
}

double cross_product(Point a, Point b, Point c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool is_convex(const vector<Point>& pts) {
    if (pts.size() < 3) return false;
    bool has_pos = false;
    bool has_neg = false;
    for (size_t i = 0; i < pts.size(); ++i) {
        double cp = cross_product(pts[i], pts[(i + 1) % pts.size()], pts[(i + 2) % pts.size()]);
        if (cp > 0) has_pos = true;
        if (cp < 0) has_neg = true;
        if (has_pos && has_neg) return false;
    }
    return true;
}

bool segments_intersect(Point p1, Point p2, Point p3, Point p4) {
    auto ccw = [](Point a, Point b, Point c) {
        return (c.y - a.y) * (b.x - a.x) > (b.y - a.y) * (c.x - a.x);
    };
    return (ccw(p1, p3, p4) != ccw(p2, p3, p4)) && (ccw(p1, p2, p3) != ccw(p1, p2, p4));
}

bool is_simple(const vector<Point>& pts) {
    size_t n = pts.size();
    if (n < 3) return true;
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue;
            if (segments_intersect(pts[i], pts[(i+1)%n], pts[j], pts[(j+1)%n])) {
                return false; 
            }
        }
    }
    return true;
}

int get_winding(double x, double y, const vector<Point>& pts) {
    int wn = 0;
    size_t n = pts.size();
    for (size_t i = 0; i < n; ++i) {
        Point p1 = pts[i];
        Point p2 = pts[(i + 1) % n];
        
        if (p1.y <= y) {
            if (p2.y > y) {
                if ((p2.x - p1.x) * (y - p1.y) - (x - p1.x) * (p2.y - p1.y) > 0) {
                    ++wn;
                }
            }
        } else {
            if (p2.y <= y) {
                if ((p2.x - p1.x) * (y - p1.y) - (x - p1.x) * (p2.y - p1.y) < 0) {
                    --wn;
                }
            }
        }
    }
    return wn;
}

void fill_poly(Image& img, const vector<Point>& pts, bool eo_mode, Color c) {
    draw_poly_outline(img, pts, c);

    if (pts.size() < 3) return;

    double min_x = W, max_x = 0, min_y = H, max_y = 0;
    for (const auto& p : pts) {
        if (p.x < min_x) min_x = p.x;
        if (p.x > max_x) max_x = p.x;
        if (p.y < min_y) min_y = p.y;
        if (p.y > max_y) max_y = p.y;
    }

    int start_x = max(0, (int)min_x);
    int end_x = min(W - 1, (int)max_x);
    int start_y = max(0, (int)min_y);
    int end_y = min(H - 1, (int)max_y);

    for (int y = start_y; y <= end_y; ++y) {
        for (int x = start_x; x <= end_x; ++x) {
            int wn = get_winding(x + 0.5, y + 0.5, pts);
            bool inside = false;
            
            if (eo_mode) {
                if (wn % 2 != 0) inside = true;
            } else {
                if (wn != 0) inside = true;
            }

            if (inside) img.set(x, y, c);
        }
    }
}

void print_poly_info(const string& name, const vector<Point>& pts) {
    cout << endl;
    cout << "Polygon: " << name << endl;
    cout << "  - Type: " << (is_simple(pts) ? "Simple" : "Complex (Self-intersecting)") << endl;
    cout << "  - Convexity: " << (is_convex(pts) ? "Convex" : "Non-convex") << endl;
    cout << "  - Vertices: " << pts.size() << endl;
    cout << endl;
}

int main() {
    Image img;

    img.clear({0, 0, 0});
    draw_line(img, 100, 100, 700, 500, {255, 255, 255});
    draw_line(img, 100, 500, 700, 100, {255, 255, 0});
    draw_line(img, 400, 50, 400, 550, {0, 255, 255});
    draw_line(img, 100, 300, 700, 300, {255, 0, 255});
    img.save("1_lines.ppm");

    img.clear({255, 255, 255});
    vector<Point> triangle = {{100, 100}, {500, 200}, {300, 500}};
    
    print_poly_info("Triangle", triangle);
    fill_poly(img, triangle, true, {0, 200, 0}); 
    draw_poly_outline(img, triangle, {0, 0, 0}); 
    img.save("2_convex.ppm");

    vector<Point> star;
    double cx = 400, cy = 300, r = 200;
    
    vector<Point> temp_pts;
    for(int i = 0; i < 5; ++i) {
        double a = -M_PI/2 + i * (2 * M_PI / 5.0);
        temp_pts.push_back({cx + r * cos(a), cy + r * sin(a)});
    }

    star.push_back(temp_pts[0]);
    star.push_back(temp_pts[2]);
    star.push_back(temp_pts[4]);
    star.push_back(temp_pts[1]);
    star.push_back(temp_pts[3]);

    print_poly_info("Star (Pentagram)", star);

    img.clear({50, 50, 50});
    fill_poly(img, star, true, {100, 100, 255});
    draw_poly_outline(img, star, {255, 0, 0});
    img.save("3_complex_eo.ppm");

    img.clear({50, 50, 50});
    fill_poly(img, star, false, {255, 100, 100});
    draw_poly_outline(img, star, {0, 255, 0});
    img.save("3_complex_nzw.ppm");

    vector<Point> degenerate = {{100, 300}, {400, 300}, {700, 300}}; 
    print_poly_info("Degenerate (Flat line)", degenerate);
    
    img.clear({0, 0, 0});
    fill_poly(img, degenerate, true, {255, 255, 0}); 
    img.save("4_degenerate.ppm");

    return 0;
}