// Headless demo of SERPENT's ICP covariance models (Talbot et al., IROS 2023) on synthetic scenes.
//
// Two scenes are sampled with isotropic Gaussian point noise:
//   * "room":     a closed 8 x 6 x 3 m box (well-constrained registration)
//   * "corridor": a 40 m long, 3 m wide corridor without end walls, seen through a 16 m window
//                 (perceptually degraded: translation along the corridor axis is unobservable)
// A source scan is registered to the target scan with PCL point-to-plane ICP, and the 6x6 pose covariance is
// computed with serpent::censi_iid_covariance and serpent::lls_iid_covariance using the
// PointToPlaneIcpNonlinearModel (the closed-form derivatives of the paper).
//
// Checks (all must hold for PASS):
//   1. room: Censi translation std-devs agree with the Monte-Carlo spread of ICP estimates (ratio in [0.5, 2]).
//   2. corridor: the Censi covariance flags the degenerate axis (sigma_x / max(sigma_y, sigma_z) > 10).
//   3. room: no such degeneracy (max/min translation sigma < 5).
#include <pcl/features/normal_3d.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>
#include <random>
#include <serpent/front_end/lidar/registration_covariance.hpp>
#include <string>
#include <vector>

using PointT = pcl::PointNormal;
using CloudT = pcl::PointCloud<PointT>;
using Model = serpent::PointToPlaneIcpNonlinearModel<PointT, PointT>;

namespace {

constexpr double kNoiseStd = 0.01;  // [m] per-axis point noise

struct Plane {
    Eigen::Vector3d origin, u, v;  // origin + a*u + b*v, a,b in [0,1]
};

std::vector<Plane> room_planes() {
    const double lx = 8.0, ly = 6.0, lz = 3.0;
    const Eigen::Vector3d o{-lx / 2, -ly / 2, -1.0};
    const Eigen::Vector3d ex{lx, 0, 0}, ey{0, ly, 0}, ez{0, 0, lz};
    return {{o, ex, ey}, {o + ez, ex, ey}, {o, ex, ez}, {o + ey, ex, ez}, {o, ey, ez}, {o + ex, ey, ez}};
}

std::vector<Plane> corridor_planes(const double x_min, const double x_max) {
    const double w = 3.0, h = 2.5;
    const Eigen::Vector3d o{x_min, -w / 2, -1.0};
    const Eigen::Vector3d ex{x_max - x_min, 0, 0}, ey{0, w, 0}, ez{0, 0, h};
    return {{o, ex, ey}, {o + ez, ex, ey}, {o, ex, ez}, {o + ey, ex, ez}};  // floor, ceiling, two walls
}

CloudT::Ptr sample(const std::vector<Plane>& planes, const double density, const Eigen::Isometry3d& T,
        std::mt19937& rng) {
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::normal_distribution<double> noise(0.0, kNoiseStd);
    auto cloud = CloudT::Ptr(new CloudT);
    for (const auto& pl : planes) {
        const int n = static_cast<int>(density * pl.u.norm() * pl.v.norm());
        for (int i = 0; i < n; ++i) {
            const Eigen::Vector3d p = pl.origin + uni(rng) * pl.u + uni(rng) * pl.v;
            const Eigen::Vector3d q = T * p + Eigen::Vector3d{noise(rng), noise(rng), noise(rng)};
            PointT pt;
            pt.x = static_cast<float>(q.x());
            pt.y = static_cast<float>(q.y());
            pt.z = static_cast<float>(q.z());
            cloud->push_back(pt);
        }
    }
    return cloud;
}

void estimate_normals(CloudT::Ptr cloud) {
    pcl::NormalEstimation<PointT, PointT> ne;
    ne.setInputCloud(cloud);
    ne.setSearchMethod(pcl::search::KdTree<PointT>::Ptr(new pcl::search::KdTree<PointT>));
    ne.setRadiusSearch(0.3);
    ne.compute(*cloud);
}

struct Result {
    Eigen::Matrix4d T;
    Eigen::Matrix<double, 6, 6> censi, lls;
    int correspondences;
    bool converged;
};

Result register_once(const std::vector<Plane>& target_planes, const std::vector<Plane>& source_planes,
        const Eigen::Isometry3d& T_true, std::mt19937& rng) {
    // target = T_true * source  =>  source points are sampled in the source frame: p_s = T_true^-1 * p_world
    auto target = sample(target_planes, 400.0, Eigen::Isometry3d::Identity(), rng);
    auto source = sample(source_planes, 200.0, T_true.inverse(), rng);
    estimate_normals(target);
    estimate_normals(source);

    pcl::IterativeClosestPointWithNormals<PointT, PointT> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(0.3);
    icp.setMaximumIterations(60);
    icp.setTransformationEpsilon(1e-12);
    icp.setEuclideanFitnessEpsilon(1e-12);
    CloudT aligned;
    icp.align(aligned);

    Result r;
    r.converged = icp.hasConverged();
    r.T = icp.getFinalTransformation().cast<double>();
    int count = 0;
    r.censi = serpent::censi_iid_covariance<Model, float>(icp, kNoiseStd * kNoiseStd, count);
    r.lls = serpent::lls_iid_covariance<Model, float>(icp, kNoiseStd * kNoiseStd, count);
    r.correspondences = count;
    return r;
}

// serpent orders the pose as [rotation (3), translation (3)]
Eigen::Vector3d trans_sigma(const Eigen::Matrix<double, 6, 6>& C) {
    return C.diagonal().tail<3>().cwiseSqrt();
}
Eigen::Vector3d rot_sigma(const Eigen::Matrix<double, 6, 6>& C) {
    return C.diagonal().head<3>().cwiseSqrt();
}

void print_vec(const char* name, const Eigen::Vector3d& v, const double scale, const char* unit) {
    std::printf("  %-34s [%10.4f %10.4f %10.4f] %s\n", name, scale * v.x(), scale * v.y(), scale * v.z(), unit);
}

}  // namespace

int main() {
    std::mt19937 rng(42);
    bool pass = true;

    Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
    T_true.rotate(Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()));
    T_true.pretranslate(Eigen::Vector3d{0.05, 0.04, -0.02});

    // ---------------- Room: Monte Carlo consistency ----------------
    const int trials = 30;
    std::printf("[demo] room scene (8x6x3 m box), point noise %.3f m, %d Monte-Carlo trials\n", kNoiseStd, trials);
    std::vector<Eigen::Matrix<double, 6, 1>> errors;
    Eigen::Matrix<double, 6, 6> mean_censi = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> mean_lls = Eigen::Matrix<double, 6, 6>::Zero();
    int converged = 0;
    for (int k = 0; k < trials; ++k) {
        const Result r = register_once(room_planes(), room_planes(), T_true, rng);
        converged += r.converged ? 1 : 0;
        const Eigen::Matrix4d dT = T_true.matrix().inverse() * r.T;
        const Eigen::AngleAxisd aa(Eigen::Matrix3d(dT.topLeftCorner<3, 3>()));
        Eigen::Matrix<double, 6, 1> e;
        e << aa.angle() * aa.axis(), dT.topRightCorner<3, 1>();
        errors.push_back(e);
        mean_censi += r.censi / trials;
        mean_lls += r.lls / trials;
        if (k == 0) {
            std::printf("  trial 0: converged=%d, correspondences=%d\n", r.converged, r.correspondences);
        }
    }
    Eigen::Matrix<double, 6, 1> mean_e = Eigen::Matrix<double, 6, 1>::Zero();
    for (const auto& e : errors) mean_e += e / trials;
    Eigen::Matrix<double, 6, 6> emp = Eigen::Matrix<double, 6, 6>::Zero();
    for (const auto& e : errors) emp += (e - mean_e) * (e - mean_e).transpose() / (trials - 1);
    print_vec("Monte-Carlo trans sigma", trans_sigma(emp), 1000.0, "mm");
    print_vec("Censi (nonlinear p2pl) trans sigma", trans_sigma(mean_censi), 1000.0, "mm");
    print_vec("LLS trans sigma", trans_sigma(mean_lls), 1000.0, "mm");
    print_vec("Monte-Carlo rot sigma", rot_sigma(emp), 180.0 / M_PI * 1000.0, "mdeg");
    print_vec("Censi rot sigma", rot_sigma(mean_censi), 180.0 / M_PI * 1000.0, "mdeg");
    print_vec("mean translation error", mean_e.tail<3>(), 1000.0, "mm");
    const Eigen::Vector3d ratio = trans_sigma(mean_censi).cwiseQuotient(trans_sigma(emp));
    print_vec("Censi / Monte-Carlo ratio", ratio, 1.0, "");
    const bool room_consistent = converged == trials && ratio.minCoeff() > 0.5 && ratio.maxCoeff() < 2.0;
    const Eigen::Vector3d room_sig = trans_sigma(mean_censi);
    const double room_aniso = room_sig.maxCoeff() / room_sig.minCoeff();
    std::printf("  converged %d/%d; check 1 (Censi consistent with Monte Carlo): %s\n", converged, trials,
            room_consistent ? "ok" : "FAILED");
    std::printf("  check 3 (room not degenerate, max/min sigma = %.2f < 5): %s\n", room_aniso,
            room_aniso < 5.0 ? "ok" : "FAILED");
    pass = pass && room_consistent && room_aniso < 5.0;

    // ---------------- Corridor: degeneracy ----------------
    std::printf("[demo] corridor scene (40 m long, 3 m wide, no end walls), source window 16 m\n");
    const Result rc = register_once(corridor_planes(-20.0, 20.0), corridor_planes(-8.0, 8.0), T_true, rng);
    const Eigen::Vector3d cs = trans_sigma(rc.censi);
    print_vec("Censi trans sigma", cs, 1000.0, "mm");
    print_vec("LLS trans sigma", trans_sigma(rc.lls), 1000.0, "mm");
    print_vec("translation error", (T_true.matrix().inverse() * rc.T).topRightCorner<3, 1>(), 1000.0, "mm");
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(rc.censi.bottomRightCorner<3, 3>());
    std::printf("  eigenvalues of translation covariance [m^2]: %.3e %.3e %.3e\n", es.eigenvalues()(0),
            es.eigenvalues()(1), es.eigenvalues()(2));
    const Eigen::Vector3d dir = es.eigenvectors().col(2);
    std::printf("  most uncertain direction: [%.3f %.3f %.3f]\n", dir.x(), dir.y(), dir.z());
    const double corridor_aniso = cs.x() / std::max(cs.y(), cs.z());
    const bool degenerate_ok = std::isfinite(corridor_aniso) && corridor_aniso > 10.0 && std::abs(dir.x()) > 0.9;
    std::printf("  check 2 (corridor axis flagged, sigma_x/max(sigma_y,sigma_z) = %.1f > 10): %s\n", corridor_aniso,
            degenerate_ok ? "ok" : "FAILED");
    pass = pass && degenerate_ok;

    std::printf("[demo] RESULT: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
