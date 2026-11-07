// Standalone test (no ROS, no gtest) for umap::boxGeometryFromUVBox.
// Build: g++ -O2 -std=c++14 -pthread -I<DOA>/src/umap/include box_geometry_test.cpp -o box_geometry_test
#include <umap/box_geometry.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

static int g_fail = 0;
#define CHECK(c, msg) do { if (!(c)) { std::printf("FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__); ++g_fail; } } while (0)

static bool sameBits(float a, float b) { return std::memcmp(&a, &b, sizeof(float)) == 0; }

// Independent re-statement of the pre-fix formulas (verbatim from the old
// umapProcess::extract_3Dbox), evaluated in the same float arithmetic.
struct Ref { float x, y, z, xw, yw, zw; };
static Ref refGeometry(int bb_x, int bb_w, int y_up, int y_down, float near_m, float far_m,
                       float fx, float fy, float px, float py) {
    const float u_center = bb_x + bb_w / 2.0f;
    const float v_center = (y_up + y_down) / 2.0f;
    const float x_front = (u_center - px) * near_m / fx;
    const float y_front = (v_center - py) * near_m / fy;
    const float front_norm = std::sqrt(x_front * x_front + y_front * y_front + near_m * near_m);
    const float thickness_z = far_m - near_m;
    const float thickness_view = thickness_z * front_norm / near_m;
    const float scale = (front_norm + thickness_view / 2.0f) / front_norm;
    Ref r;
    r.x = x_front * scale; r.y = y_front * scale; r.z = near_m * scale;
    r.xw = std::max(0.1f, bb_w * near_m / fx);
    r.yw = std::max(0.1f, (y_down - y_up) * near_m / fy);
    r.zw = std::max(0.1f, thickness_view);
    return r;
}

int main() {
    const float fx = 525.f, fy = 525.f, px = 319.5f, py = 239.5f;
    umap::BoxGeometry g;

    // 1. The observed bug: min_dist = 0, U-map row 0 -> depth_in_near == 0 -> must be rejected.
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 0.0f, 0.5f, fx, fy, px, py, g),
          "depth_in_near == 0 must return false");
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 1e-6f, 0.5f, fx, fy, px, py, g),
          "depth_in_near below epsilon must return false");
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, -0.5f, 0.5f, fx, fy, px, py, g),
          "negative depth_in_near must return false");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, nan, 0.5f, fx, fy, px, py, g), "NaN near");
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 2.0f, nan, fx, fy, px, py, g), "NaN far");
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 2.0f, inf, fx, fy, px, py, g), "inf far");
    CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 2.0f, 2.5f, nan, fy, px, py, g), "NaN fx");

    // 2. Normal box at ~2 m: bit-identical to the old formula.
    {
        const int bb_x = 280, bb_w = 60, y_up = 150, y_down = 330;
        const float near_m = 2.0f, far_m = 2.6f;
        CHECK(umap::boxGeometryFromUVBox(bb_x, bb_w, y_up, y_down, near_m, far_m, fx, fy, px, py, g),
              "normal box must be accepted");
        const Ref r = refGeometry(bb_x, bb_w, y_up, y_down, near_m, far_m, fx, fy, px, py);
        CHECK(sameBits(g.x, r.x) && sameBits(g.y, r.y) && sameBits(g.z, r.z), "centroid identical to old formula");
        CHECK(sameBits(g.x_width, r.xw) && sameBits(g.y_width, r.yw) && sameBits(g.z_width, r.zw),
              "sizes identical to old formula");
        // Sanity on physical values: on-axis-ish box, z close to near + thickness/2.
        CHECK(g.z > 2.2f && g.z < 2.4f, "z around 2.3 m");
        CHECK(std::isfinite(g.x) && std::isfinite(g.y), "finite x,y");
        std::printf("normal box: x=%.6f y=%.6f z=%.6f  w=%.6f h=%.6f t=%.6f\n",
                    g.x, g.y, g.z, g.x_width, g.y_width, g.z_width);
    }

    // 3. Off-axis box (far left/top corner, 5 m): finite and identical to the old formula.
    {
        const int bb_x = 5, bb_w = 30, y_up = 10, y_down = 90;
        const float near_m = 5.0f, far_m = 5.4f;
        CHECK(umap::boxGeometryFromUVBox(bb_x, bb_w, y_up, y_down, near_m, far_m, fx, fy, px, py, g),
              "off-axis box must be accepted");
        const Ref r = refGeometry(bb_x, bb_w, y_up, y_down, near_m, far_m, fx, fy, px, py);
        CHECK(sameBits(g.x, r.x) && sameBits(g.y, r.y) && sameBits(g.z, r.z), "off-axis centroid identical");
        CHECK(sameBits(g.x_width, r.xw) && sameBits(g.y_width, r.yw) && sameBits(g.z_width, r.zw),
              "off-axis sizes identical");
        CHECK(std::isfinite(g.x) && std::isfinite(g.y) && std::isfinite(g.z), "off-axis finite");
        CHECK(g.x < 0.f && g.y < 0.f, "off-axis box lies left/up of the optical axis");
    }

    // 4. Small but physical depth just above epsilon is still accepted and finite.
    CHECK(umap::boxGeometryFromUVBox(300, 20, 200, 260, 0.05f, 0.1f, fx, fy, px, py, g) && std::isfinite(g.x),
          "near = 5 cm accepted");

    // 5. Output untouched on rejection.
    {
        umap::BoxGeometry keep; keep.x = 42.f;
        CHECK(!umap::boxGeometryFromUVBox(100, 40, 120, 300, 0.0f, 0.5f, fx, fy, px, py, keep) && keep.x == 42.f,
              "out must be untouched when returning false");
    }

    std::printf(g_fail ? "FAIL: %d check(s) failed\n" : "PASS: box_geometry_test\n", g_fail);
    return g_fail ? 1 : 0;
}
