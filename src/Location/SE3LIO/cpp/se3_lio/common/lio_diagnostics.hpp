#pragma once
// Standalone examples; no dependency on ROS or either project's filter classes.
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace lio_debug {
inline double nan() { return std::numeric_limits<double>::quiet_NaN(); }

// Capture at the prediction, before ANY correction of the current scan.
// P is the marginal covariance for exactly the columns represented by H:
// in ALIVE/GenZ, H has 12 columns and P = P_prior.topLeftCorner(12, 12).
struct Prior {
    Eigen::VectorXd nu, weights;  // weights = inverse measurement variances
    Eigen::MatrixXd H, P;
    std::vector<int> rows;       // original row indices, excluding silenced rows
    double nis = nan();

    void capture(const Eigen::VectorXd &h, const Eigen::MatrixXd &jacobian,
                 const Eigen::VectorXd &inverse_variance,
                 const Eigen::MatrixXd &prior_covariance) {
        *this = Prior{};
        if (jacobian.rows() != h.size() || inverse_variance.size() != h.size() ||
            prior_covariance.rows() != jacobian.cols() ||
            prior_covariance.cols() != jacobian.cols())
            throw std::invalid_argument("diagnostics: incompatible H, h, W, P");
        if (!h.allFinite() || !jacobian.allFinite() ||
            !inverse_variance.allFinite() || (inverse_variance.array() <= 0).any())
            throw std::invalid_argument("diagnostics: invalid measurement row");
        for (int i = 0; i < h.size(); ++i) {
            // GenZ's silenceRow sets BOTH H and h to zero.
            if (h(i) == 0.0 && jacobian.row(i).squaredNorm() == 0.0) continue;
            rows.push_back(i);
        }
        const int m = static_cast<int>(rows.size());
        nu.resize(m); weights.resize(m); H.resize(m, jacobian.cols());
        for (int j = 0; j < m; ++j) {
            nu(j) = h(rows[j]); weights(j) = inverse_variance(rows[j]);
            H.row(j) = jacobian.row(rows[j]);
        }
        P = (0.5 * (prior_covariance + prior_covariance.transpose())).eval();
        if (!m || !P.allFinite()) return;
        Eigen::LLT<Eigen::MatrixXd> chol(P);
        if (chol.info() != Eigen::Success) return;  // keep NaN; do not mask bad P
        const Eigen::VectorXd root_w = weights.array().sqrt();
        const Eigen::VectorXd b = root_w.asDiagonal() * nu;
        const Eigen::MatrixXd A = root_w.asDiagonal() * H * chol.matrixL();
        const Eigen::MatrixXd B = Eigen::MatrixXd::Identity(A.cols(), A.cols()) +
                                   A.transpose() * A;
        const Eigen::VectorXd u = B.ldlt().solve(A.transpose() * b);
        // Equivalent to nu^T (H P H^T + W^-1)^-1 nu, without an m x m
        // factorization or subtraction of two nearly equal scalar energies.
        if (u.allFinite()) nis = (b - A * u).squaredNorm() + u.squaredNorm();
    }
    double rmse() const { return nu.size() ? std::sqrt(nu.squaredNorm()/nu.size()) : nan(); }
};

// Freeze these primitives on the SAME callback that captures Prior.
// Keep all rows in their original order; Prior::rows selects the active ones.
struct Observation {
    enum Kind { Plane, Point } kind = Plane;
    Eigen::Vector3d point_lidar = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    Eigen::Vector3d target_world = Eigen::Vector3d::Zero();
    double d = 0.0;
};

// Adapter for filters whose state is a homogeneous pose matrix. Points already
// expressed in the IMU body use identity LiDAR-to-body extrinsics.
struct PoseState {
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond offset_R_L_I = Eigen::Quaterniond::Identity();
    Eigen::Vector3d offset_T_L_I = Eigen::Vector3d::Zero();
};

template<class State>
Eigen::VectorXd posteriorResidual(const std::vector<Observation> &frozen,
                                 const Prior &prior, const State &post) {
    Eigen::VectorXd residual(prior.rows.size());
    for (int j = 0; j < residual.size(); ++j) {
        const auto &o = frozen.at(prior.rows[j]);
        const Eigen::Vector3d q = post.rot *
            (post.offset_R_L_I * o.point_lidar + post.offset_T_L_I) + post.pos;
        residual(j) = o.kind == Observation::Plane ?
            -(o.normal.dot(q) + o.d) : -(q - o.target_world).norm();
    }
    return residual;  // convention matches data.h = z - h(x)
}

class Csv {
    std::ofstream out;
public:
    explicit Csv(const std::string &path) : out(path) {
        if (!out) throw std::runtime_error("cannot open diagnostics CSV: " + path);
        out << "stamp,n_obs,nis,nis_per_dof,innovation_rmse_m,posterior_rmse_m,"
               "post_R_energy_per_dof,dp_w_x_m,dp_w_y_m,dp_w_z_m,"
               "dtheta_b_x_rad,dtheta_b_y_rad,dtheta_b_z_rad,"
               "sigma_p_x_m,sigma_p_y_m,sigma_p_z_m,"
               "sigma_rot_x_rad,sigma_rot_y_rad,sigma_rot_z_rad,applied\n";
        out << std::setprecision(17);
        out.flush();  // make the header visible as soon as recording is enabled
    }
    template<class State, class Covariance>
    void write(double stamp, const State &pred, const State &post,
               const Covariance &P_post, const Prior &prior,
               const Eigen::VectorXd &post_residual, bool applied = true) {
        const int m = static_cast<int>(prior.nu.size());
        if (post_residual.size() != m)
            throw std::invalid_argument("posterior residual must use frozen prior rows");
        const Eigen::Vector3d dp = post.pos - pred.pos;
        const Eigen::Matrix3d relative = pred.rot.toRotationMatrix().transpose() *
                                         post.rot.toRotationMatrix();
        const Eigen::AngleAxisd aa(relative);
        const Eigen::Vector3d dr = aa.angle() * aa.axis();
        const double post_rmse = m ? std::sqrt(post_residual.squaredNorm()/m) : nan();
        const double post_energy = m ?
            (post_residual.array().square() * prior.weights.array()).sum()/m : nan();
        out << stamp << ',' << m << ',' << prior.nis << ','
            << (m ? prior.nis/m : nan()) << ',' << prior.rmse() << ','
            << post_rmse << ',' << post_energy;
        for (int i = 0; i < 3; ++i) out << ',' << dp(i);
        for (int i = 0; i < 3; ++i) out << ',' << dr(i);
        for (int i = 0; i < 6; ++i)
            out << ',' << (P_post(i,i) >= 0 ? std::sqrt(P_post(i,i)) : nan());
        out << ',' << static_cast<int>(applied) << '\n';
    }
    void flush() { out.flush(); }
};

// One Recorder per estimator instance, used on that estimator's update thread.
// begin() MUST precede every scan update, including updates with no valid rows.
class Recorder {
    Csv csv_;
    Prior prior_;
    Eigen::MatrixXd P12_;
    std::vector<Observation> frozen_;
    bool captured_ = false;

    template<class Matches>
    void addPlanes(const Matches &matches) {
        for (const auto &match : matches) {
            Observation o;
            o.point_lidar = match.point;
            o.normal = match.normal;
            o.d = match.d;
            frozen_.push_back(o);
        }
    }
public:
    explicit Recorder(const std::string &path) : csv_(path) {}
    template<class Covariance>
    void begin(const Covariance &P, int observed_columns = 12) {
        captured_ = false;
        prior_ = Prior{};
        frozen_.clear();
        P12_ = P.topLeftCorner(observed_columns, observed_columns);
    }
    template<class Matches>
    void capturePlaneRows(const Eigen::VectorXd &h, const Eigen::MatrixXd &H,
                          const Eigen::VectorXd &weights, const Matches &matches) {
        if (captured_) return;
        prior_.capture(h, H, weights, P12_);
        addPlanes(matches);
        if (frozen_.size() != static_cast<std::size_t>(h.size()))
            throw std::invalid_argument("plane rows and frozen matches disagree");
        captured_ = true;
    }
    template<class Data, class Matches>
    void capturePlanes(const Data &data, const Matches &matches) {
        if (captured_ || !data.valid) return;
        capturePlaneRows(data.h, data.h_x, data.R, matches);
    }
    template<class Data, class Planes, class Points>
    void captureHybrid(const Data &data, const Planes &planes, const Points &points) {
        if (captured_ || !data.valid) return;
        prior_.capture(data.h, data.h_x, data.R, P12_);
        addPlanes(planes);
        for (const auto &match : points) {
            Observation o;
            o.kind = Observation::Point;
            o.point_lidar = match.point;
            o.target_world = match.point_center;
            frozen_.push_back(o);
        }
        if (frozen_.size() != static_cast<std::size_t>(data.h.size()))
            throw std::invalid_argument("hybrid rows and frozen matches disagree");
        captured_ = true;
    }
    template<class State, class Covariance>
    void write(double stamp, const State &pred, const State &post,
               const Covariance &P_post, bool accepted = true) {
        csv_.write(stamp, pred, post, P_post, prior_,
                   posteriorResidual(frozen_, prior_, post),
                   accepted && captured_ && !prior_.rows.empty());
    }
    void flush() { csv_.flush(); }
};
}  // namespace lio_debug
