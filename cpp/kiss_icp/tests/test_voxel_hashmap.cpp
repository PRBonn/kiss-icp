// MIT License
//
// Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
// Stachniss.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
#include <Eigen/Core>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <sophus/se3.hpp>
#include <tuple>
#include <vector>

#include "kiss_icp/core/Registration.hpp"
#include "kiss_icp/core/VoxelHashMap.hpp"
#include "kiss_icp/core/VoxelUtils.hpp"

namespace {

void check(bool cond, const char *msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        std::exit(1);
    }
}

struct SplitMix64 {
    uint64_t state;
    explicit SplitMix64(uint64_t seed) : state(seed) {}
    uint64_t next() {
        uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double uniform(double lo, double hi) {
        const double u = static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0);
        return lo + (hi - lo) * u;
    }
};

std::tuple<Eigen::Vector3d, double> reference_closest_neighbor(const kiss_icp::VoxelHashMap &vmap,
                                                               const Eigen::Vector3d &query) {
    static const std::array<kiss_icp::Voxel, 27> shifts{
        {kiss_icp::Voxel{0, 0, 0},   kiss_icp::Voxel{1, 0, 0},   kiss_icp::Voxel{-1, 0, 0},
         kiss_icp::Voxel{0, 1, 0},   kiss_icp::Voxel{0, -1, 0},  kiss_icp::Voxel{0, 0, 1},
         kiss_icp::Voxel{0, 0, -1},  kiss_icp::Voxel{1, 1, 0},   kiss_icp::Voxel{1, -1, 0},
         kiss_icp::Voxel{-1, 1, 0},  kiss_icp::Voxel{-1, -1, 0}, kiss_icp::Voxel{1, 0, 1},
         kiss_icp::Voxel{1, 0, -1},  kiss_icp::Voxel{-1, 0, 1},  kiss_icp::Voxel{-1, 0, -1},
         kiss_icp::Voxel{0, 1, 1},   kiss_icp::Voxel{0, 1, -1},  kiss_icp::Voxel{0, -1, 1},
         kiss_icp::Voxel{0, -1, -1}, kiss_icp::Voxel{1, 1, 1},   kiss_icp::Voxel{1, 1, -1},
         kiss_icp::Voxel{1, -1, 1},  kiss_icp::Voxel{1, -1, -1}, kiss_icp::Voxel{-1, 1, 1},
         kiss_icp::Voxel{-1, 1, -1}, kiss_icp::Voxel{-1, -1, 1}, kiss_icp::Voxel{-1, -1, -1}}};
    const auto voxel = kiss_icp::PointToVoxel(query, vmap.voxel_size_);
    Eigen::Vector3d best = Eigen::Vector3d::Zero();
    double best_dist = std::numeric_limits<double>::max();
    for (const auto &shift : shifts) {
        const auto search = vmap.map_.find(voxel + shift);
        if (search == vmap.map_.end()) continue;
        for (const auto &pt : search.value()) {
            const double d = (pt - query).norm();
            if (d < best_dist) {
                best = pt;
                best_dist = d;
            }
        }
    }
    return std::make_tuple(best, best_dist);
}

void test_empty_and_sentinel() {
    kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
    const auto [pt, dist] = vmap.GetClosestNeighbor(Eigen::Vector3d(1.2, -3.4, 5.6));
    check(pt == Eigen::Vector3d::Zero(), "empty map must return Zero neighbor");
    check(dist == std::numeric_limits<double>::max(), "empty map must return DBL_MAX distance");

    // Empty vector entry inside map must also safely return sentinel.
    vmap.map_[kiss_icp::Voxel(0, 0, 0)] = {};
    const auto [pt_e, dist_e] = vmap.GetClosestNeighbor(Eigen::Vector3d(0.1, 0.2, 0.3));
    check(pt_e == Eigen::Vector3d::Zero(), "empty voxel must return Zero neighbor");
    check(dist_e == std::numeric_limits<double>::max(), "empty voxel must return DBL_MAX distance");
}

void test_ties_and_extreme_values() {
    kiss_icp::VoxelHashMap vmap(2.0, 100.0, 20);
    const Eigen::Vector3d p1(0.5, 0.0, 0.0);
    const Eigen::Vector3d p2(-0.5, 0.0, 0.0);
    vmap.AddPoints({p1, p2});

    // Equidistant points: first point inserted must win (strict < tie-break).
    const auto [pt_tie, dist_tie] = vmap.GetClosestNeighbor(Eigen::Vector3d(0.0, 0.0, 0.0));
    check(pt_tie == p1, "exact tie must keep first point");
    check(dist_tie == 0.5, "exact tie distance must be 0.5");

    // Zero-distance coincidence.
    const auto [pt_zero, dist_zero] = vmap.GetClosestNeighbor(p2);
    check(pt_zero == p2, "coincident query must return exact point");
    check(dist_zero == 0.0, "coincident query must return 0.0 distance");

    // Overflowing squaredNorm and NaN coordinates must be rejected.
    kiss_icp::VoxelHashMap ext(1.0, 1e300, 20);
    ext.map_[kiss_icp::Voxel(0, 0, 0)] = {
        Eigen::Vector3d(1e200, 0.0, 0.0),
        Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
    };
    const auto [pt_bad, dist_bad] = ext.GetClosestNeighbor(Eigen::Vector3d(0.1, 0.1, 0.1));
    check(pt_bad == Eigen::Vector3d::Zero(), "overflow/NaN-only voxel must return Zero");
    check(dist_bad == std::numeric_limits<double>::max(),
          "overflow/NaN-only voxel must return DBL_MAX");

    // Valid finite point after overflow/NaN must still be selected.
    const Eigen::Vector3d p_ok(0.2, 0.3, 0.4);
    ext.map_[kiss_icp::Voxel(0, 0, 0)].push_back(p_ok);
    const auto [pt_ok, dist_ok] = ext.GetClosestNeighbor(Eigen::Vector3d(0.1, 0.1, 0.1));
    check(pt_ok == p_ok, "valid finite point after overflow/NaN must be found");
    check(std::fabs(dist_ok - (p_ok - Eigen::Vector3d(0.1, 0.1, 0.1)).norm()) <= 1e-15,
          "valid finite point distance mismatch");
}

void test_add_points_resolution_and_cap() {
    // voxel_size = 2.0, max_points_per_voxel = 4 => map_resolution = sqrt(4/4) = 1.0
    kiss_icp::VoxelHashMap vmap(2.0, 100.0, 4);
    const Eigen::Vector3d p0(0.1, 0.1, 0.1);
    const Eigen::Vector3d p_too_close(0.1 + 0.99, 0.1, 0.1);   // dist = 0.99 < 1.0 -> rejected
    const Eigen::Vector3d p_far_enough(0.1 + 1.01, 0.1, 0.1);  // dist = 1.01 >= 1.0 -> accepted
    const Eigen::Vector3d p2(0.1, 1.2, 0.1);                   // accepted (3rd point)
    const Eigen::Vector3d p3(0.1, 0.1, 1.2);                   // accepted (4th point, hits cap)
    const Eigen::Vector3d p4(1.2, 1.2, 1.2);                   // rejected (cap = 4 reached)

    vmap.AddPoints({p0, p_too_close, p_far_enough, p2, p3, p4});
    const auto cloud = vmap.Pointcloud();
    check(cloud.size() == 4,
          "AddPoints must enforce both map_resolution2 and max_points_per_voxel");
    check(cloud[0] == p0 && cloud[1] == p_far_enough && cloud[2] == p2 && cloud[3] == p3,
          "AddPoints accepted unexpected point set");
}

void test_stencil_and_random_clouds() {
    // Verify every shift in the 27-voxel stencil is searched.
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
                const Eigen::Vector3d pt(0.5 + dx, 0.5 + dy, 0.5 + dz);
                vmap.AddPoints({pt});
                const auto [nn, dist] = vmap.GetClosestNeighbor(Eigen::Vector3d(0.5, 0.5, 0.5));
                check(nn == pt, "27-voxel stencil neighbor missed");
                check(std::fabs(dist - (pt - Eigen::Vector3d(0.5, 0.5, 0.5)).norm()) <= 1e-15,
                      "27-voxel stencil distance mismatch");
            }
        }
    }

    // Random multi-config cloud parity against independent norm()-based reference.
    struct Cfg {
        double voxel_size;
        unsigned int max_pts;
    };
    const std::array<Cfg, 4> cfgs{{{1.0, 20}, {0.5, 20}, {0.7, 15}, {1.5, 5}}};
    for (size_t ci = 0; ci < cfgs.size(); ++ci) {
        SplitMix64 rng(1000 + ci * 97);
        kiss_icp::VoxelHashMap vmap(cfgs[ci].voxel_size, 100.0, cfgs[ci].max_pts);
        std::vector<Eigen::Vector3d> pts;
        pts.reserve(3000);
        for (int i = 0; i < 3000; ++i) {
            const double x = rng.uniform(-25.0, 25.0);
            const double y = rng.uniform(-25.0, 25.0);
            const double z = rng.uniform(-5.0, 5.0);
            pts.emplace_back(x, y, z);
        }
        vmap.AddPoints(pts);

        for (int q = 0; q < 500; ++q) {
            const double x = rng.uniform(-26.0, 26.0);
            const double y = rng.uniform(-26.0, 26.0);
            const double z = rng.uniform(-6.0, 6.0);
            const Eigen::Vector3d query(x, y, z);
            const auto [nn, dist] = vmap.GetClosestNeighbor(query);
            const auto [ref_nn, ref_dist] = reference_closest_neighbor(vmap, query);
            check(nn == ref_nn, "random cloud closest neighbor mismatch");
            check(dist == ref_dist, "random cloud closest distance must be exact");
        }
    }
}

void test_registration_loop() {
    SplitMix64 rng(4242);
    std::vector<Eigen::Vector3d> map_cloud;
    map_cloud.reserve(2000);
    for (int i = 0; i < 2000; ++i) {
        const double az = rng.uniform(-3.141592653589793, 3.141592653589793);
        const double el = rng.uniform(-0.3, 0.2);
        const double r = rng.uniform(3.0, 30.0);
        const double cr = r * std::cos(el);
        map_cloud.emplace_back(cr * std::cos(az), cr * std::sin(az), r * std::sin(el));
    }
    kiss_icp::VoxelHashMap vmap(1.0, 100.0, 20);
    vmap.AddPoints(map_cloud);

    Eigen::Matrix<double, 6, 1> twist;
    twist << 0.15, -0.08, 0.04, 0.01, -0.015, 0.02;
    const Sophus::SE3d T_true = Sophus::SE3d::exp(twist);
    const Sophus::SE3d T_inv = T_true.inverse();
    std::vector<Eigen::Vector3d> query_cloud;
    query_cloud.reserve(map_cloud.size());
    for (const auto &p : map_cloud) query_cloud.push_back(T_inv * p);

    kiss_icp::Registration reg(50, 1e-4, 1);
    const Sophus::SE3d T_est = reg.AlignPointsToMap(query_cloud, vmap, Sophus::SE3d(), 2.0, 0.5);
    const double pose_err = (T_est.inverse() * T_true).log().norm();
    check(pose_err < 1e-3, "ICP registration failed to recover known SE(3) pose");
}

}  // namespace

int main() {
    test_empty_and_sentinel();
    test_ties_and_extreme_values();
    test_add_points_resolution_and_cap();
    test_stencil_and_random_clouds();
    test_registration_loop();
    std::printf("test_voxel_hashmap: ALL PASSED\n");
    return 0;
}
