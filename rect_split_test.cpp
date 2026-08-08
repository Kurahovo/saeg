#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

struct RectPatch {
    double x0;
    double y0;
    double x1;
    double y1;
    double z;
};

bool near_eq(double a, double b) {
    return std::fabs(a - b) <= 1e-7;
}

int failures = 0;

void check(bool ok, const char* name) {
    if (ok) {
        printf("PASS: %s\n", name);
    } else {
        printf("FAIL: %s\n", name);
        ++failures;
    }
}

void add_rect(std::vector<RectPatch>& out, double x0, double y0, double x1, double y1, double z) {
    if (x1 - x0 > 1e-9 && y1 - y0 > 1e-9) {
        out.push_back({x0, y0, x1, y1, z});
    }
}

bool overlaps(const RectPatch& p, double cx0, double cy0, double cx1, double cy1) {
    return p.x0 < cx1 - 1e-9 &&
           p.x1 > cx0 + 1e-9 &&
           p.y0 < cy1 - 1e-9 &&
           p.y1 > cy0 + 1e-9;
}

bool contains(const RectPatch& p, double x, double y) {
    return x >= p.x0 - 1e-9 &&
           x <= p.x1 + 1e-9 &&
           y >= p.y0 - 1e-9 &&
           y <= p.y1 + 1e-9;
}

void insert_rect_cut(std::vector<RectPatch>& patches, double cx0, double cy0, double cx1, double cy1, double z_cut) {
    if (cx0 > cx1) std::swap(cx0, cx1);
    if (cy0 > cy1) std::swap(cy0, cy1);

    std::vector<RectPatch> out;

    for (const auto& p : patches) {
        if (!overlaps(p, cx0, cy0, cx1, cy1)) {
            add_rect(out, p.x0, p.y0, p.x1, p.y1, p.z);
            continue;
        }

        double ox0 = std::max(p.x0, cx0);
        double oy0 = std::max(p.y0, cy0);

        double ox1 = std::min(p.x1, cx1);
        double oy1 = std::min(p.y1, cy1);

        add_rect(out, p.x0, p.y0, ox0, p.y1, p.z);
        add_rect(out, ox1, p.y0, p.x1, p.y1, p.z);

        add_rect(out, ox0, p.y0, ox1, oy0, p.z);
        add_rect(out, ox0, oy1, ox1, p.y1, p.z);

        double new_z = std::min(p.z, z_cut);

        add_rect(out, ox0, oy0, ox1, oy1, new_z);
    }

    patches = out;
}

double height_at(const std::vector<RectPatch>& patches, double x, double y) {
    for (const auto& p : patches) {
        if (contains(p, x, y)) {
            return p.z;
        }
    }

    return 9999.0;
}

int main() {
    std::vector<RectPatch> patches;

    patches.push_back({0.0, 0.0, 500.0, 500.0, 0.0});

    check(near_eq(height_at(patches, 250.0, 250.0), 0.0), "initial height");

    insert_rect_cut(patches, 100.0, 100.0, 200.0, 300.0, -20.0);

    check(patches.size() == 5, "first rect cut count");

    check(near_eq(height_at(patches, 150.0, 200.0), -20.0), "inside first cut");
    check(near_eq(height_at(patches, 50.0, 200.0), 0.0), "left of first cut");
    check(near_eq(height_at(patches, 250.0, 200.0), 0.0), "right of first cut");
    check(near_eq(height_at(patches, 150.0, 50.0), 0.0), "below first cut");
    check(near_eq(height_at(patches, 150.0, 350.0), 0.0), "above first cut");

    insert_rect_cut(patches, 150.0, 200.0, 250.0, 400.0, -35.0);

    check(near_eq(height_at(patches, 175.0, 250.0), -35.0), "deeper overlap");
    check(near_eq(height_at(patches, 125.0, 150.0), -20.0), "old cut remains");
    check(near_eq(height_at(patches, 225.0, 350.0), -35.0), "new cut only");
    check(near_eq(height_at(patches, 225.0, 150.0), 0.0), "outside both cuts");

    insert_rect_cut(patches, 120.0, 120.0, 180.0, 180.0, -10.0);

    check(near_eq(height_at(patches, 140.0, 140.0), -20.0), "shallower cut does not raise");

    check(near_eq(height_at(patches, -10.0, 250.0), 9999.0), "outside stock");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
