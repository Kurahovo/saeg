#include <cstdio>
#include <cmath>
#include <vector>

struct Interval {
    double x0;
    double x1;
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

void add_interval(std::vector<Interval>& out, double x0, double x1, double z) {
    if (x1 - x0 > 1e-9) {
        out.push_back({x0, x1, z});
    }
}

void merge_intervals(std::vector<Interval>& intervals) {
    std::vector<Interval> out;

    for (const auto& in : intervals) {
        if (out.empty()) {
            out.push_back(in);
            continue;
        }

        Interval& last = out.back();

        if (near_eq(last.x1, in.x0) && near_eq(last.z, in.z)) {
            last.x1 = in.x1;
        } else {
            out.push_back(in);
        }
    }

    intervals = out;
}

void insert_cut(std::vector<Interval>& intervals, double a, double b, double z_cut) {
    if (a > b) {
        double t = a;
        a = b;
        b = t;
    }

    std::vector<Interval> out;

    for (const auto& in : intervals) {
        if (in.x1 <= a + 1e-9 || in.x0 >= b - 1e-9) {
            add_interval(out, in.x0, in.x1, in.z);
            continue;
        }

        double left = in.x0;
        if (a > left) left = a;

        double right = in.x1;
        if (b < right) right = b;

        if (in.x0 < left - 1e-9) {
            add_interval(out, in.x0, left, in.z);
        }

        double new_z = in.z;
        if (z_cut < new_z) {
            new_z = z_cut;
        }

        add_interval(out, left, right, new_z);

        if (right < in.x1 - 1e-9) {
            add_interval(out, right, in.x1, in.z);
        }
    }

    intervals = out;
    merge_intervals(intervals);
}

double height_at_x(const std::vector<Interval>& intervals, double x) {
    for (const auto& in : intervals) {
        if (x >= in.x0 - 1e-9 && x <= in.x1 + 1e-9) {
            return in.z;
        }
    }

    return 9999.0;
}

bool interval_is(const Interval& in, double x0, double x1, double z) {
    return near_eq(in.x0, x0) && near_eq(in.x1, x1) && near_eq(in.z, z);
}

int main() {
    std::vector<Interval> s;

    s.push_back({0.0, 500.0, 0.0});

    check(near_eq(height_at_x(s, 250.0), 0.0), "initial height");

    insert_cut(s, 100.0, 200.0, -20.0);

    check(s.size() == 3, "first cut count");
    check(interval_is(s[0], 0.0, 100.0, 0.0), "first left");
    check(interval_is(s[1], 100.0, 200.0, -20.0), "first middle");
    check(interval_is(s[2], 200.0, 500.0, 0.0), "first right");

    check(near_eq(height_at_x(s, 50.0), 0.0), "first height outside left");
    check(near_eq(height_at_x(s, 150.0), -20.0), "first height inside");
    check(near_eq(height_at_x(s, 250.0), 0.0), "first height outside right");

    insert_cut(s, 150.0, 250.0, -35.0);

    check(s.size() == 4, "deeper cut count");
    check(interval_is(s[0], 0.0, 100.0, 0.0), "deeper seg 0");
    check(interval_is(s[1], 100.0, 150.0, -20.0), "deeper seg 1");
    check(interval_is(s[2], 150.0, 250.0, -35.0), "deeper seg 2");
    check(interval_is(s[3], 250.0, 500.0, 0.0), "deeper seg 3");

    insert_cut(s, 120.0, 180.0, -10.0);

    check(s.size() == 4, "shallower cut count");
    check(near_eq(height_at_x(s, 125.0), -20.0), "shallower does not raise upper part");
    check(near_eq(height_at_x(s, 180.0), -35.0), "shallower does not raise deeper part");

    insert_cut(s, 50.0, 300.0, -40.0);

    check(s.size() == 3, "broad deeper cut count");
    check(interval_is(s[0], 0.0, 50.0, 0.0), "broad left");
    check(interval_is(s[1], 50.0, 300.0, -40.0), "broad middle");
    check(interval_is(s[2], 300.0, 500.0, 0.0), "broad right");

    check(near_eq(height_at_x(s, 75.0), -40.0), "broad height inside");
    check(near_eq(height_at_x(s, 400.0), 0.0), "broad height outside");

    if (failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("FAILURES: %d\n", failures);
    }

    return failures;
}
