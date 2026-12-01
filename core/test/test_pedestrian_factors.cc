// P9-C unit tests for the pedestrian factors (core/include/PedestrianFactors.h, core/src/PedestrianBA.cc).
//   1. analytic Jacobian == central-difference Jacobian, one test per factor (both camera-pose vertex types where the edge is templated)
//   2. absorption: a person observed only by camera-relative factors leaves the camera block of the information matrix unchanged
//      (P2 result as a unit test), and a positive control: motion-prior coupling does reach the camera
//   3. flag off: nothing is created and no file is opened
//   usage: test_pedestrian_factors
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "GraphDump.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include <memory>
#include <cstdlib>
#include <Eigen/Dense>
#include <opencv2/core/core.hpp>

#include "PedestrianBA.h"
#include "PedestrianFactors.h"
#include "PedestrianFloorGate.h"
#include "PedestrianGate.h"
#include "Pedestrians.h"

using namespace ORB_SLAM3;
using namespace ORB_SLAM3::ped;

static int failures = 0;
#define CHECK(cond, msg)                                 \
    do                                                   \
    {                                                    \
        if (!(cond))                                     \
        {                                                \
            std::cerr << "FAIL: " << msg << std::endl;   \
            ++failures;                                  \
        }                                                \
        else                                             \
            std::cout << "ok:   " << msg << std::endl;   \
    } while (0)

static std::mt19937 rng(7);
static double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static Eigen::Vector3d V3(double s) { return Eigen::Vector3d(U(-s, s), U(-s, s), U(-s, s)); }

static Eigen::Matrix3d RandRot()
{
    Eigen::Vector3d w = V3(0.6);
    return Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
}

// ---- camera pose vertices ---------------------------------------------------------------------------------------
static g2o::VertexSE3Expmap *MakeSE3(const Eigen::Matrix3d &R, const Eigen::Vector3d &t)
{
    auto *v = new g2o::VertexSE3Expmap();
    v->setEstimate(g2o::SE3Quat(R, t));
    return v;
}

static VertexPose *MakeImu(const Eigen::Matrix3d &Rcw, const Eigen::Vector3d &tcw)
{
    // camera-IMU extrinsics: a fixed non-trivial rotation (TESSE-like axis permutation plus offset)
    Eigen::Matrix3d Rbc;
    Rbc << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    Eigen::Vector3d tbc(0.05, -0.02, 0.03);
    auto *v = new VertexPose();
    ImuCamPose p;
    p.pCamera.resize(1, nullptr);
    p.SetParam({Rcw}, {tcw}, {Rbc}, {tbc}, 0.0);
    v->setEstimate(p);
    return v;
}

// ---- generic numerical Jacobian ---------------------------------------------------------------------------------
static Eigen::MatrixXd NumJac(g2o::OptimizableGraph::Edge *e, int vi, double h = 1e-6)
{
    auto *v = static_cast<g2o::OptimizableGraph::Vertex *>(e->vertex(vi));
    const int d = v->dimension();
    e->computeError();
    const int m = e->dimension();
    Eigen::MatrixXd J(m, d);
    for (int k = 0; k < d; ++k)
    {
        Eigen::VectorXd delta = Eigen::VectorXd::Zero(d);
        delta(k) = h;
        v->push();
        v->oplus(delta.data());
        e->computeError();
        Eigen::VectorXd ep = Eigen::Map<const Eigen::VectorXd>(e->errorData(), m);
        v->pop();
        delta(k) = -h;
        v->push();
        v->oplus(delta.data());
        e->computeError();
        Eigen::VectorXd em = Eigen::Map<const Eigen::VectorXd>(e->errorData(), m);
        v->pop();
        J.col(k) = (ep - em) / (2 * h);
    }
    e->computeError();
    return J;
}

template <class E>
static bool TryBinary(g2o::OptimizableGraph::Edge *e, int vi, Eigen::MatrixXd &out)
{
    auto *b = dynamic_cast<E *>(e);
    if (!b)
        return false;
    out = vi == 0 ? Eigen::MatrixXd(b->jacobianOplusXi()) : Eigen::MatrixXd(b->jacobianOplusXj());
    return true;
}

template <class E>
static bool TryUnary(g2o::OptimizableGraph::Edge *e, int, Eigen::MatrixXd &out)
{
    auto *b = dynamic_cast<E *>(e);
    if (!b)
        return false;
    out = Eigen::MatrixXd(b->jacobianOplusXi());
    return true;
}

template <class E>
static bool TryMulti(g2o::OptimizableGraph::Edge *e, int vi, Eigen::MatrixXd &out)
{
    auto *b = dynamic_cast<E *>(e);
    if (!b)
        return false;
    out = b->Jac(vi);
    return true;
}

static Eigen::MatrixXd Analytic(g2o::OptimizableGraph::Edge *e, int vi)
{
    // g2o's Jacobian members are Eigen::Maps into a JacobianWorkspace: allocate it, then call the workspace overload
    g2o::JacobianWorkspace ws;
    ws.updateSize(e);
    ws.allocate();
    e->linearizeOplus(ws);
    Eigen::MatrixXd J;
    typedef g2o::VertexSE3Expmap SE3;
    typedef g2o::VertexSBAPointXYZ Pt;
    if (TryBinary<g2o::BaseBinaryEdge<2, Eigen::Vector2d, VertexPedState, SE3>>(e, vi, J) ||
        TryBinary<g2o::BaseBinaryEdge<2, Eigen::Vector2d, VertexPedState, VertexPose>>(e, vi, J) ||
        TryBinary<g2o::BaseBinaryEdge<2, Eigen::Vector2d, Pt, SE3>>(e, vi, J) ||
        TryBinary<g2o::BaseBinaryEdge<2, Eigen::Vector2d, Pt, VertexPose>>(e, vi, J) || TryBinary<EdgePedWna>(e, vi, J) ||
        TryMulti<EdgePedLogRange<SE3>>(e, vi, J) || TryMulti<EdgePedLogRange<VertexPose>>(e, vi, J) || TryUnary<EdgePedBiasPrior>(e, vi, J) || TryMulti<EdgePedTie1>(e, vi, J) ||
        TryMulti<EdgePedTie2>(e, vi, J) || TryMulti<EdgePedFloorContact<SE3>>(e, vi, J) || TryMulti<EdgePedFloorContact<VertexPose>>(e, vi, J) ||
        TryMulti<EdgePedFloorPx<SE3>>(e, vi, J) || TryMulti<EdgePedFloorPx<VertexPose>>(e, vi, J) ||
        TryMulti<EdgePedLevelPx<SE3>>(e, vi, J) || TryMulti<EdgePedLevelPx<VertexPose>>(e, vi, J) ||
        TryBinary<EdgePedPointOnLevel>(e, vi, J) || TryBinary<EdgePedScaleAnchor<SE3>>(e, vi, J) || TryBinary<EdgePedScaleAnchor<VertexPose>>(e, vi, J) || TryBinary<EdgePedScaleAnchorV2<SE3>>(e, vi, J) || TryBinary<EdgePedScaleAnchorV2<VertexPose>>(e, vi, J) || TryBinary<EdgePedPlatformHeight<SE3>>(e, vi, J) || TryBinary<EdgePedPlatformHeight<VertexPose>>(e, vi, J) ||
        TryUnary<EdgePedScaleAnchorV22<SE3>>(e, vi, J) || TryUnary<EdgePedScaleAnchorV22<VertexPose>>(e, vi, J) || TryUnary<EdgePedVelPrior>(e, vi, J))
        return J;
    throw std::runtime_error("unhandled edge type in Analytic()");
}

static void CheckEdge(g2o::OptimizableGraph::Edge *e, const std::string &name, double tol = 1e-5)
{
    for (int vi = 0; vi < static_cast<int>(e->vertices().size()); ++vi)
    {
        const Eigen::MatrixXd A = Analytic(e, vi), N = NumJac(e, vi);
        const double err = (A - N).cwiseAbs().maxCoeff(), scale = std::max(1.0, N.cwiseAbs().maxCoeff());
        std::ostringstream ss;
        ss << name << ": vertex " << vi << " analytic vs numeric Jacobian max |diff| " << err << " (scale " << scale << ")";
        CHECK(err < tol * scale, ss.str());
    }
}

template <class PoseV>
static PoseV *MakePose(const Eigen::Matrix3d &, const Eigen::Vector3d &);
template <>
g2o::VertexSE3Expmap *MakePose<g2o::VertexSE3Expmap>(const Eigen::Matrix3d &R, const Eigen::Vector3d &t) { return MakeSE3(R, t); }
template <>
VertexPose *MakePose<VertexPose>(const Eigen::Matrix3d &R, const Eigen::Vector3d &t) { return MakeImu(R, t); }

template <class PoseV>
static void JacobianTests(const char *tag)
{
    const Eigen::Matrix3d R = RandRot();
    const Eigen::Vector3d t = V3(0.5);
    PoseV *pose = MakePose<PoseV>(R, t);
    const Eigen::Vector3d Xw = R.transpose() * (Eigen::Vector3d(0.4, -0.3, 6.0) - t); // in front of the camera
    VertexPedState state;
    Vec6 x;
    x << Xw, V3(1.0);
    state.setEstimate(x);
    g2o::VertexSBAPointXYZ foot;
    foot.setEstimate(Xw + Eigen::Vector3d(0.2, -0.1, -0.9));

    {
            EdgePedReproj<VertexPedState, PoseV> e(415.7, 415.7, 360.0, 240.0);
            e.setVertex(0, &state);
        e.setVertex(1, pose);
        e.setMeasurement(Eigen::Vector2d(371.0, 232.0));
        CheckEdge(&e, std::string("root reprojection [") + tag + "]");
    }
    {
        EdgePedReproj<g2o::VertexSBAPointXYZ, PoseV> e(415.7, 415.7, 360.0, 240.0);
        e.setVertex(0, &foot);
        e.setVertex(1, pose);
        e.setMeasurement(Eigen::Vector2d(355.0, 290.0));
        CheckEdge(&e, std::string("footprint reprojection [") + tag + "]");
    }
    {
        // R16 scale anchor: e = log z_corr - log z_m with z_corr = z_c (v_p - cy) / (v_f - cy); residual value, zero point, sign under a map rescale, Jacobians
        const double fx = 415.7, cy = 240.0, cL = 0.855387, H0 = 1.70, lpx = 97.0, vp = 301.0, vf = 310.0;
        const Eigen::Vector3d Xc3 = R * foot.estimate() + t;
        const double zm = fx * cL * H0 / lpx, ratio = (vp - cy) / (vf - cy);
        EdgePedScaleAnchor<PoseV> e;
        e.setVertex(0, &foot);
        e.setVertex(1, pose);
        e.setMeasurement(std::log(zm) - std::log(ratio));
        e.computeError();
        CHECK(std::abs(e.error()(0) - (std::log(Xc3(2) * ratio) - std::log(zm))) < 1e-12, std::string("scale anchor [") + tag + "]: e = log z_corr - log z_m");
        CheckEdge(&e, std::string("scale anchor [") + tag + "]");
        // a point at the stature-implied depth has e = 0; the same map shrunk by s about the camera has e = log s
        g2o::VertexSBAPointXYZ pt;
        const Eigen::Vector3d Xc0(0.3, 0.9, zm / ratio);
        pt.setEstimate(R.transpose() * (Xc0 - t));
        EdgePedScaleAnchor<PoseV> e2;
        e2.setVertex(0, &pt);
        e2.setVertex(1, pose);
        e2.setMeasurement(std::log(zm) - std::log(ratio));
        e2.computeError();
        CHECK(std::abs(e2.error()(0)) < 1e-12, std::string("scale anchor [") + tag + "]: zero at the stature-implied depth");
        pt.setEstimate(R.transpose() * (0.87 * Xc0 - t));
        e2.computeError();
        CHECK(std::abs(e2.error()(0) - std::log(0.87)) < 1e-12, std::string("scale anchor [") + tag + "]: a map too small by s gives e = log s < 0");
        CheckEdge(&e2, std::string("scale anchor, shrunk [") + tag + "]");
    }
    {
        EdgePedLogRange<PoseV> e;
        e.setVertex(0, &state);
        e.setVertex(1, pose);
        e.setMeasurement(std::log(415.7) + std::log(0.91) + std::log(1.70) - std::log(150.0));
        CheckEdge(&e, std::string("nose-heel log range [") + tag + "]");
    }
    {
        // erratum (P9-C3b): the error is log of the optical-axis depth, not of the ray length
        EdgePedLogRange<PoseV> e;
        e.setVertex(0, &state);
        e.setVertex(1, pose);
        e.setMeasurement(0.3);
        e.computeError();
        const Eigen::Vector3d Xc3 = R * Xw + t;
        CHECK(std::abs(e.error()(0) - (std::log(Xc3(2)) - 0.3)) < 1e-12, std::string("log range [") + tag + "]: error = log z_c - measurement (depth, not ray length)");
        CHECK(std::abs(std::log(Xc3(2)) - std::log(Xc3.norm())) > 1e-3, std::string("log range [") + tag + "]: the test geometry distinguishes z from the ray length");
        // with the per-track bias vertex
        ped::VertexPedBias bias;
        bias.setEstimate(0.04);
        EdgePedLogRange<PoseV> eb(true);
        eb.setVertex(0, &state);
        eb.setVertex(1, pose);
        eb.setVertex(2, &bias);
        eb.setMeasurement(0.3);
        eb.computeError();
        CHECK(std::abs(eb.error()(0) - (std::log(Xc3(2)) - (0.3 + 0.04))) < 1e-12, std::string("log range with bias [") + tag + "]: error = log z_c - (meas + b)");
        CheckEdge(&eb, std::string("nose-heel log depth with bias [") + tag + "]");
        EdgePedBiasPrior pr;
        pr.setVertex(0, &bias);
        pr.setMeasurement(0.0);
        CheckEdge(&pr, std::string("bias prior [") + tag + "]");
    }
    // vertex ownership: the stack objects above are not owned by a graph
    delete pose;
}


// ---- P9-C3 floor contact ------------------------------------------------------------------------------------------
// camera ~1.5 m above the floor z = zf, looking forward-down; foot ray through (u, v); the person's root above the ground point.
template <class PoseV>
static void FloorTests(const char *tag)
{
    const double fx = 415.7, cx = 360.0, cy = 240.0, zf = 0.2;
    // world: z up. Camera at (0.3, -0.2, 1.7), optical axis forward (+x world) pitched 12 deg down, y_cam down.
    const Eigen::Matrix3d Rwc0 = (Eigen::Matrix3d() << 0, 0, 1, -1, 0, 0, 0, -1, 0).finished(); // cam x = -world y, cam y = -world z, cam z = world x
    const Eigen::Matrix3d Rwc = Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitY()).toRotationMatrix() * Rwc0; // rotation about world +y by +0.21: the forward axis (+x) tilts down
    const Eigen::Vector3d C(0.3, -0.2, 1.7);
    const Eigen::Matrix3d Rcw = Rwc.transpose();
    const Eigen::Vector3d tcw = -Rcw * C;
    PoseV *pose = MakePose<PoseV>(Rcw, tcw);
    const double u = 372.0, v = 330.0;
    VertexPedState state;
    Vec6 x;
    x << 3.1, -0.15, 1.15, 0.2, 0.1, 0.0;
    state.setEstimate(x);

    // A: fixed plane
    EdgePedFloorContact<PoseV> A(fx, fx, cx, cy, u, v, 0, zf, 0.036, /*poseGradient=*/true);
    A.setVertex(0, &state);
    A.setVertex(1, pose);
    A.setMeasurement(Eigen::Vector2d(u, v));
    {
        const auto g = A.Geometry();
        CHECK(std::abs(g.G(2) - (zf + 0.036)) < 1e-10, std::string("floor contact A [") + tag + "]: ground point on the plane z = zf + delta");
        // the ground point projects back to the foot pixel
        const Eigen::Vector3d Xc = Rcw * g.G + tcw;
        CHECK(std::abs(fx * Xc(0) / Xc(2) + cx - u) < 1e-8 && std::abs(fx * Xc(1) / Xc(2) + cy - v) < 1e-8,
              std::string("floor contact A [") + tag + "]: ground point lies on the foot ray");
        CHECK(g.s > 0 && g.den < 0, std::string("floor contact A [") + tag + "]: ray points down, depth positive");
        A.computeError();
        CHECK(std::abs(A.error()(0) - (g.G(0) - 3.1)) < 1e-12 && std::abs(A.error()(1) - (g.G(1) + 0.15)) < 1e-12,
              std::string("floor contact A [") + tag + "]: residual = (G - p)_xy");
    }
    CheckEdge(&A, std::string("floor contact A (pose gradient) [") + tag + "]");
    {
        // "pedestrian only": the pose block is exactly zero, the state block is unchanged
        EdgePedFloorContact<PoseV> Ap(fx, fx, cx, cy, u, v, 0, zf, 0.036, /*poseGradient=*/false);
        Ap.setVertex(0, &state);
        Ap.setVertex(1, pose);
        const Eigen::MatrixXd J1 = Analytic(&Ap, 1), J0 = Analytic(&Ap, 0), J0a = Analytic(&A, 0);
        CHECK(J1.cwiseAbs().maxCoeff() == 0.0, std::string("floor contact A pedestrian-only [") + tag + "]: pose Jacobian block is exactly zero");
        CHECK((J0 - J0a).cwiseAbs().maxCoeff() == 0.0, std::string("floor contact A pedestrian-only [") + tag + "]: state block unchanged");
        CHECK(NumJac(&Ap, 1).cwiseAbs().maxCoeff() > 1e-3, std::string("floor contact A pedestrian-only [") + tag + "]: the residual does depend on the pose (stop-gradient is deliberate)");
    }
    // B: k = 4 live points; plane height = mean z
    std::vector<g2o::VertexSBAPointXYZ *> pts;
    const double dz[4] = {0.03, -0.02, 0.05, -0.01};
    for (int i = 0; i < 4; ++i)
    {
        auto *pv = new g2o::VertexSBAPointXYZ();
        pv->setEstimate(Eigen::Vector3d(2.5 + 0.3 * i, -0.4 + 0.2 * i, zf + dz[i]));
        pts.push_back(pv);
    }
    EdgePedFloorContact<PoseV> B(fx, fx, cx, cy, u, v, 4, 99.0, 0.036, /*poseGradient=*/true);
    B.setVertex(0, &state);
    B.setVertex(1, pose);
    for (int i = 0; i < 4; ++i)
        B.setVertex(2 + i, pts[i]);
    B.setMeasurement(Eigen::Vector2d(u, v));
    CHECK(std::abs(B.PlaneHeight() - (zf + (0.03 - 0.02 + 0.05 - 0.01) / 4 + 0.036)) < 1e-12, std::string("floor contact B [") + tag + "]: plane height = mean z of the k points + delta");
    CheckEdge(&B, std::string("floor contact B [") + tag + "]");
    // B reduces to A when the camera and the static points are fixed and every neighbour lies on the floor plane
    for (int i = 0; i < 4; ++i)
        pts[i]->setEstimate(Eigen::Vector3d(2.5 + 0.3 * i, -0.4 + 0.2 * i, zf));
    A.computeError();
    B.computeError();
    CHECK((A.error() - B.error()).cwiseAbs().maxCoeff() < 1e-12, std::string("floor contact B == A [") + tag + "]: same residual when all neighbours are on the plane");
    CHECK((Analytic(&A, 0) - Analytic(&B, 0)).cwiseAbs().maxCoeff() < 1e-12 && (Analytic(&A, 1) - Analytic(&B, 1)).cwiseAbs().maxCoeff() < 1e-12,
          std::string("floor contact B == A [") + tag + "]: same state and pose Jacobians (camera/points fixed = the extra blocks are not used)");
    // lifting the neighbours by dz moves the ground point away from the camera by dz/tan(depression) in the viewing direction (sign check of dG/dzp)
    for (int i = 0; i < 4; ++i)
        pts[i]->setEstimate(Eigen::Vector3d(2.5 + 0.3 * i, -0.4 + 0.2 * i, zf + 0.1));
    {
        const auto gB = B.Geometry(), gA = A.Geometry();
        const Eigen::Vector3d dh = (gB.G - gA.G).template head<2>().homogeneous();
        CHECK(gB.G(2) > gA.G(2) + 0.09 && (gB.G.template head<2>() - C.head<2>()).norm() < (gA.G.template head<2>() - C.head<2>()).norm(),
              std::string("floor contact B [") + tag + "]: a higher plane puts the ground point higher and nearer to the camera");
        (void)dh;
    }
    for (auto *pv : pts)
        delete pv;
    delete pose;
}

static void RegionalFloorTests()
{
    std::mt19937 g(11);
    std::normal_distribution<double> n01(0.0, 1.0);
    std::uniform_real_distribution<double> uni(-3.0, 3.0);
    std::vector<Eigen::Vector3d> pts;
    for (int i = 0; i < 600; ++i) pts.emplace_back(uni(g), uni(g), 0.12 + 0.015 * n01(g));       // floor
    for (int i = 0; i < 150; ++i) pts.emplace_back(uni(g) * 0.3, uni(g) * 0.3, 0.75 + 0.01 * n01(g)); // table top
    for (int i = 0; i < 200; ++i) pts.emplace_back(uni(g), 3.0, 0.2 + 1.8 * std::abs(uni(g)) / 3.0);   // wall
    for (int i = 0; i < 300; ++i) pts.emplace_back(uni(g), uni(g), 2.4 + 0.02 * n01(g));          // ceiling (above the camera: excluded)
    const auto f = PedestrianBA::RegionalFloor(pts, Eigen::Vector2d(0, 0), 1.6, 2.0, 0.05, 0.3, 30, 0.25);
    CHECK(f.ok && std::abs(f.zf - 0.12) < 0.03, "regional floor: the floor mode (not table, wall or ceiling) is found");
    const auto f2 = PedestrianBA::RegionalFloor(pts, Eigen::Vector2d(0, 0), 1.6, 0.01, 0.05, 0.3, 30, 0.25);
    CHECK(!f2.ok, "regional floor: too few points in the region -> not ok");
    const auto f3 = PedestrianBA::RegionalFloor(pts, Eigen::Vector2d(0, 0), 0.05, 2.0, 0.05, 0.3, 30, 0.25);
    CHECK(!f3.ok, "regional floor: camera below every point -> not ok");
    const auto f4 = PedestrianBA::RegionalFloor(pts, Eigen::Vector2d(0, 0), 1.6, 2.0, 0.05, 0.3, 30, 0.25);
    CHECK(f4.zf == f.zf && f4.nMode == f.nMode, "regional floor: deterministic");
    {   // a scene where the table top has more points than the floor: the highest mode is the table, the lowest significant mode is the floor
        std::vector<Eigen::Vector3d> q2;
        for (int i = 0; i < 150; ++i) q2.emplace_back(uni(g) * 0.5, uni(g) * 0.5, 0.75 + 0.01 * n01(g));
        for (int i = 0; i < 90; ++i) q2.emplace_back(uni(g), uni(g), 0.05 + 0.01 * n01(g));
        const auto hi = PedestrianBA::RegionalFloor(q2, Eigen::Vector2d(0, 0), 1.6, 3.0, 0.05, 0.3, 30, 1.0);
        const auto lo = PedestrianBA::RegionalFloor(q2, Eigen::Vector2d(0, 0), 1.6, 3.0, 0.05, 0.3, 30, 0.25);
        CHECK(hi.ok && std::abs(hi.zf - 0.75) < 0.03, "regional floor: q = 1 takes the highest mode (the table)");
        CHECK(lo.ok && std::abs(lo.zf - 0.05) < 0.03, "regional floor: q = 0.25 takes the lowest significant mode (the floor)");
    }
    auto shuffled = pts;
    std::shuffle(shuffled.begin(), shuffled.end(), g);
    const auto f5 = PedestrianBA::RegionalFloor(shuffled, Eigen::Vector2d(0, 0), 1.6, 2.0, 0.05, 0.3, 30, 0.25);
    CHECK(f5.zf == f.zf, "regional floor: independent of the point order");
}

static void FloorIoTests()
{
    // reader: F rows
    char dirt[] = "/tmp/p9c3_reader_XXXXXX";
    char *dir = mkdtemp(dirt);
    CHECK(dir != nullptr, "temporary directory");
    PedestrianParams::Get() = PedestrianParams();
    PedestrianParams::Get().enabled = true;
    const std::string d(dir);
    auto write = [&](const std::string &name, const std::string &body) {
        std::FILE *f = std::fopen((d + "/" + name).c_str(), "w");
        std::fputs(body.c_str(), f);
        std::fclose(f);
    };
    write("0000000000001000000.ped.txt", "# stamp 1.0 image 0\nP 3 100.0 200.0 50.0 120.0\nP 7 300.0 210.0 0.0 90.0\nF 7 301.5 400.25 0.8\n");
    PedestrianFrameReader rd(d);
    const auto fr = rd.Read(1.0);
    CHECK(fr->obs.size() == 2 && !fr->obs[0].hasFoot && fr->obs[1].hasFoot && fr->obs[1].footU == 301.5 && fr->obs[1].footV == 400.25 && fr->obs[1].footScore == 0.8,
          "reader: an F row attaches the lowest-foot pixel to the P row of the same track");
    write("0000000000002000000.ped.txt", "P 3 100.0 200.0 50.0 120.0\nF 9 301.5 400.25 0.8\n");
    bool threw = false;
    try { rd.Read(2.0); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "reader: an F row without a P row of the same track throws");
    write("0000000000003000000.ped.txt", "P 3 100.0 200.0 50.0 120.0\nF 3 1 2 0.8\nF 3 1 2 0.8\n");
    threw = false;
    try { rd.Read(3.0); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "reader: two F rows for one track throw");
    PedestrianParams::Get() = PedestrianParams();
    // settings
    const std::string base =
        "%YAML:1.0\n---\nPedestrians.Enabled: 1\nPedestrians.RootPxSigma: 1.5\nPedestrians.LogDepthSigma: 0.031\nPedestrians.SkeletonOverStature: 0.9027\n"
        "Pedestrians.StatureFixedM: 1.7\nPedestrians.Qv: 0.1386\nPedestrians.FootprintPxSigma: 2.0\nPedestrians.T1Sigma: 0.02\nPedestrians.T2Sigma: 0.1\n"
        "Pedestrians.CRoot: 0.55\nPedestrians.CLeg: 0.55\nPedestrians.MinTrackKeyframes: 3\nPedestrians.MinStanceBoxPx: 80\nPedestrians.MinFootObservations: 2\n"
        "Pedestrians.MinLpx: 0.0\nPedestrians.HuberScale: 1.0\nPedestrians.MaskHeightM: 1.773\nPedestrians.GateCenter: -0.0043\nPedestrians.GateSigma: 0.0417\n"
        "Pedestrians.GateK: 0.0\nPedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 0\nPedestrians.Dir: /x\n";
    const std::string fl = "Pedestrians.FloorSigmaRadialM: 0.4\nPedestrians.FloorSigmaTangentialM: 0.2\nPedestrians.FloorRegionRadiusM: 3.0\nPedestrians.FloorMinPoints: 30\nPedestrians.FloorLowModeFraction: 0.25\nPedestrians.FloorContactOffsetM: 0.036\nPedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.042\nPedestrians.BiasMinContacts: 0\n"
                           "Pedestrians.FloorBinM: 0.05\nPedestrians.FloorBelowCameraM: 0.3\nPedestrians.FloorPlausM: 0.3\n";
    auto cfg = [&](const std::string &extra) {
        cv::FileStorage fs(base + extra, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        return PedestrianParams::Configure(fs);
    };
    threw = false;
    try { cfg(""); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "settings: Pedestrians.FloorContact is required when the flag is on (no default)");
    CHECK(cfg("Pedestrians.FloorContact: none\nPedestrians.TrackBias: 0\n") && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::None, "settings: FloorContact none reads no floor key");
    threw = false;
    try { cfg("Pedestrians.FloorContact: regional\n"); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "settings: FloorContact regional with missing sigma keys throws");
    CHECK(cfg("Pedestrians.FloorContact: regional\n" + fl) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Regional, "settings: regional");
    threw = false;
    try { cfg("Pedestrians.FloorContact: joint\n" + fl); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "settings: joint without FloorNeighbours / radius / band throws");
    CHECK(cfg("Pedestrians.FloorContact: joint\n" + fl + "Pedestrians.FloorNeighbours: 5\nPedestrians.FloorNeighbourRadiusM: 1.0\nPedestrians.FloorBandM: 0.15\n") &&
              PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Joint && PedestrianParams::Get().floorNeighbours == 5,
          "settings: joint");
    threw = false;
    try { cfg("Pedestrians.FloorContact: bogus\n"); } catch (const std::runtime_error &) { threw = true; }
    CHECK(threw, "settings: an unknown FloorContact value throws");
    PedestrianParams::Get() = PedestrianParams();
}

// ---- P9-C4: anisotropic WNA prior, innovation gate, settings ---------------------------------------------------------
static void C4Tests()
{
    // 1. anisotropic WNA: information == Q^-1 with Q = diag(qh, qh, qz) kron [[dt^3/3, dt^2/2],[dt^2/2, dt]] (state order p(3), v(3))
    {
        const double dt = 0.37, qh = 0.1383, qz = 0.0096;
        VertexPedState a, b;
        Vec6 xa, xb;
        xa << V3(2), V3(1);
        xb << V3(2), V3(1);
        a.setEstimate(xa);
        b.setEstimate(xb);
        EdgePedWna e;
        e.setVertex(0, &a);
        e.setVertex(1, &b);
        e.setMeasurement(Vec6::Zero());
        e.SetDt(dt, Eigen::Vector3d(qh, qh, qz));
        CheckEdge(&e, "anisotropic white-noise-acceleration prior");
        const Eigen::Vector3d q(qh, qh, qz);
        Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
        for (int k = 0; k < 3; ++k)
        {
            Q(k, k) = q(k) * dt * dt * dt / 3;
            Q(k, 3 + k) = Q(3 + k, k) = q(k) * dt * dt / 2;
            Q(3 + k, 3 + k) = q(k) * dt;
        }
        const Eigen::Matrix<double, 6, 6> Qinv = Q.inverse();
        CHECK((e.information() - Qinv).cwiseAbs().maxCoeff() / Qinv.cwiseAbs().maxCoeff() < 1e-12, "aniso WNA: information == Q^-1 with Q = diag(q_h, q_h, q_z) (x) [[dt^3/3, dt^2/2],[dt^2/2, dt]]");
        CHECK((e.information() * Q - Eigen::Matrix<double, 6, 6>::Identity()).cwiseAbs().maxCoeff() < 1e-10, "aniso WNA: information * Q == I");
        // the z axis is stiffer by qh/qz exactly; x and y are identical
        CHECK(std::abs(e.information()(2, 2) / e.information()(0, 0) - qh / qz) < 1e-9 && e.information()(0, 0) == e.information()(1, 1), "aniso WNA: z block = (q_h / q_z) x the horizontal block; x == y");
        // isotropic path bit-identical to the pre-C4 closed form
        EdgePedWna iso;
        iso.SetDt(dt, 0.1386);
        const double q0 = 0.1386;
        Eigen::Matrix<double, 6, 6> I = Eigen::Matrix<double, 6, 6>::Zero();
        const double A = 12.0 / (q0 * dt * dt * dt), B = -6.0 / (q0 * dt * dt), C = 4.0 / (q0 * dt);
        I.topLeftCorner<3, 3>() = A * Eigen::Matrix3d::Identity();
        I.topRightCorner<3, 3>() = B * Eigen::Matrix3d::Identity();
        I.bottomLeftCorner<3, 3>() = B * Eigen::Matrix3d::Identity();
        I.bottomRightCorner<3, 3>() = C * Eigen::Matrix3d::Identity();
        CHECK((iso.information() - I).cwiseAbs().maxCoeff() == 0.0, "isotropic WNA information is bit-identical to the pre-C4 closed form");
    }
    // 2. settings
    {
        const std::string base =
            "%YAML:1.0\n---\nPedestrians.Enabled: 1\nPedestrians.RootPxSigma: 1.5\nPedestrians.LogDepthSigma: 0.031\nPedestrians.SkeletonOverStature: 0.9027\n"
            "Pedestrians.StatureFixedM: 1.7\nPedestrians.Qv: 0.1386\nPedestrians.FootprintPxSigma: 2.0\nPedestrians.T1Sigma: 0.02\nPedestrians.T2Sigma: 0.1\n"
            "Pedestrians.CRoot: 0.55\nPedestrians.CLeg: 0.55\nPedestrians.MinTrackKeyframes: 3\nPedestrians.MinStanceBoxPx: 80\nPedestrians.MinFootObservations: 2\n"
            "Pedestrians.MinLpx: 0.0\nPedestrians.HuberScale: 1.0\nPedestrians.MaskHeightM: 1.773\nPedestrians.GateCenter: -0.0043\nPedestrians.GateSigma: 0.0417\n"
            "Pedestrians.GateK: 0.0\nPedestrians.FloorContact: none\nPedestrians.TrackBias: 0\nPedestrians.Dir: /x\n";
        const std::string gate = "Pedestrians.InnovGate: 1\nPedestrians.InnovChi2Dof2: 9.21034\nPedestrians.InnovChi2Dof3: 11.34487\nPedestrians.InnovFreeKeyframes: 2\n"
                                 "Pedestrians.InnovReinitRejections: 3\nPedestrians.InnovP0PosXY: 0.2\nPedestrians.InnovP0PosZ: 0.06\nPedestrians.InnovP0VelXY: 0.19\nPedestrians.InnovP0VelZ: 0.08\n"
                                 "Pedestrians.InnovScaleK3: 0.5\nPedestrians.InnovScaleK4: 0.8\nPedestrians.InnovScaleK5: 1.5\nPedestrians.InnovScaleK6: 2.0\n";
        auto cfg = [&](const std::string &extra) {
            cv::FileStorage fs(base + extra, cv::FileStorage::READ | cv::FileStorage::MEMORY);
            return PedestrianParams::Configure(fs);
        };
        auto throws = [&](const std::string &extra) {
            try { cfg(extra); } catch (const std::runtime_error &) { return true; }
            return false;
        };
        CHECK(throws(""), "C4 settings: Pedestrians.MotionPrior is required (no default)");
        CHECK(throws("Pedestrians.MotionPrior: isotropic\n"), "C4 settings: Pedestrians.InnovGate is required (no default)");
        CHECK(cfg("Pedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 0\n") && PedestrianParams::Get().motionPrior == PedestrianParams::MotionPrior::Isotropic && !PedestrianParams::Get().innovGate,
              "C4 settings: isotropic, gate off reads no other key");
        CHECK(throws("Pedestrians.MotionPrior: anisotropic\nPedestrians.InnovGate: 0\n"), "C4 settings: anisotropic without QvH / QvZ throws");
        CHECK(cfg("Pedestrians.MotionPrior: anisotropic\nPedestrians.QvH: 0.1383\nPedestrians.QvZ: 0.0096\nPedestrians.InnovGate: 0\n") && PedestrianParams::Get().qvH == 0.1383 && PedestrianParams::Get().qvZ == 0.0096,
              "C4 settings: anisotropic");
        CHECK(throws("Pedestrians.MotionPrior: bogus\nPedestrians.InnovGate: 0\n"), "C4 settings: unknown MotionPrior throws");
        CHECK(throws("Pedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 1\n"), "C4 settings: gate on without its keys throws");
        CHECK(cfg("Pedestrians.MotionPrior: isotropic\n" + gate) && PedestrianParams::Get().innovGate && !PedestrianParams::Get().innovShadow && PedestrianParams::Get().innovReinitRejections == 3 &&
                  PedestrianParams::Get().innovScale[0] == 0.5 && PedestrianParams::Get().innovScale[3] == 2.0,
              "C4 settings: gate on, with the s_k scales");
        {
            std::string shadow = gate;
            shadow.replace(shadow.find("Pedestrians.InnovGate: 1"), 24, "Pedestrians.InnovGate: 2");
            CHECK(cfg("Pedestrians.MotionPrior: isotropic\n" + shadow) && PedestrianParams::Get().innovGate && PedestrianParams::Get().innovShadow, "C4 settings: InnovGate 2 = shadow (log only)");
            std::string noscale = gate.substr(0, gate.find("Pedestrians.InnovScaleK3"));
            CHECK(throws("Pedestrians.MotionPrior: isotropic\n" + noscale), "C4 settings: gate on without InnovScaleK* throws");
            CHECK(throws("Pedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 3\n"), "C4 settings: InnovGate 3 throws");
        }
        PedestrianParams::Get() = PedestrianParams();
    }
    // 3. innovation gate: analytic cases of the production test (PedestrianGate.h)
    {
        PedestrianParams P;
        P.rootPxSigma = 1.5;
        P.logDepthSigma = 0.031;
        P.qv = 0.1386;
        P.motionPrior = PedestrianParams::MotionPrior::Isotropic;
        P.innovChi2Dof2 = 9.21034;
        P.innovChi2Dof3 = 11.34487;
        P.innovFreeKeyframes = 2;
        P.innovReinitRejections = 3;
        P.innovP0PosXY = 0.2;
        P.innovP0PosZ = 0.06;
        P.innovP0VelXY = 0.19;
        P.innovP0VelZ = 0.08;
        const double fx = 415.7, fy = 415.7, cx = 360, cy = 240;
        const Eigen::Matrix3d Rcw = Eigen::Matrix3d::Identity();
        const Eigen::Vector3d tcw(0, 0, 0);
        const Eigen::Vector3d p(1.0, 0.2, 6.0), v(0.3, -0.1, 0.0);
        const double dt = 0.2;
        const Eigen::Vector3d ph = p + v * dt;
        const double u0 = fx * ph(0) / ph(2) + cx, v0 = fy * ph(1) / ph(2) + cy, lz0 = std::log(ph(2));
        GateTest t0 = InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0, v0, true, lz0);
        CHECK(t0.ok && t0.dof == 3 && t0.d2 < 1e-18 && !t0.reject, "gate: a measurement equal to the prediction has d^2 = 0 and is kept (dof 3)");
        GateTest t2 = InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0, v0, false, 123.0);
        CHECK(t2.ok && t2.dof == 2 && t2.d2 < 1e-18, "gate: without a range measurement dof = 2 and the log-range value is not read");
        // d^2 of a pure pixel offset equals the analytic value: y^T S^-1 y with S = J Sigma_pp J^T + R
        const double du = 7.0;
        GateTest t1 = InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + du, v0, true, lz0);
        Eigen::Matrix3d Jc = Eigen::Matrix3d::Zero();
        Jc(0, 0) = fx / ph(2); Jc(0, 2) = -fx * ph(0) / (ph(2) * ph(2)); Jc(1, 1) = fy / ph(2); Jc(1, 2) = -fy * ph(1) / (ph(2) * ph(2)); Jc(2, 2) = 1.0 / ph(2);
        Eigen::Matrix3d Spp = Eigen::Matrix3d::Zero();   // F P0 F^T + Q, position block, per axis
        for (int a = 0; a < 3; ++a)
        {
            const double sp = a < 2 ? P.innovP0PosXY : P.innovP0PosZ, sv = a < 2 ? P.innovP0VelXY : P.innovP0VelZ;
            Spp(a, a) = sp * sp + dt * dt * sv * sv + P.qv * dt * dt * dt / 3.0;
        }
        Eigen::Matrix3d S = Jc * Spp * Jc.transpose();
        S.diagonal() += Eigen::Vector3d(1.5 * 1.5, 1.5 * 1.5, 0.031 * 0.031);
        const Eigen::Vector3d y(du, 0, 0);
        const double d2 = y.dot(S.inverse() * y);
        CHECK(std::abs(t1.d2 - d2) < 1e-9 * d2, "gate: d^2 of a pixel offset equals y^T (J (F P0 F^T + Q) J^T + R)^-1 y");
        // the threshold: scale the offset until d^2 crosses chi2(0.99, 3); the rejection flips exactly there
        const double s_cross = std::sqrt(P.innovChi2Dof3 / d2) * du;
        CHECK(!InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 0.999 * s_cross, v0, true, lz0).reject && InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 1.001 * s_cross, v0, true, lz0).reject,
              "gate: rejection flips at d^2 = chi2(0.99, 3)");
        // s_k scales the covariance: the same offset is rejected at scale 1 and kept at a scale that moves the threshold above its d^2
        {
            const double dd = InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 1.001 * s_cross, v0, true, lz0).d2;
            CHECK(InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 1.001 * s_cross, v0, true, lz0, 1.0).reject && !InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 1.001 * s_cross, v0, true, lz0, 1.01 * dd / P.innovChi2Dof3).reject &&
                      InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0 + 1.001 * s_cross, v0, true, lz0, 0.5).reject,
                  "gate: the scale s_k moves the rejection threshold (d^2 itself is unscaled)");
        }
        // anisotropic Q is the active prior: a vertical offset is judged with q_z, not q_h
        PedestrianParams Pa = P;
        Pa.motionPrior = PedestrianParams::MotionPrior::Anisotropic;
        Pa.qvH = 0.1383;
        Pa.qvZ = 0.0096;
        const double dv_px = 5.0;
        CHECK(InnovationTest(Pa, p, v, 2.0, Rcw, tcw, fx, fy, cx, cy, u0, v0 + dv_px, false, 0).d2 != InnovationTest(P, p, v, 2.0, Rcw, tcw, fx, fy, cx, cy, u0, v0 + dv_px, false, 0).d2,
              "gate: the active (anisotropic) Q enters the covariance");
        CHECK(!InnovationTest(P, p, v, dt, Rcw, tcw, fx, fy, cx, cy, u0, v0, true, lz0).reject && !InnovationTest(P, Eigen::Vector3d(0, 0, -1), v, dt, Rcw, tcw, fx, fy, cx, cy, 0, 0, true, 0).ok,
              "gate: a prediction behind the image plane is not testable (kept, counted)");
        // chain: free keyframes, rejection, re-initialisation after 3 consecutive rejections
        GateChain ch;
        GateTest rej;
        rej.ok = true; rej.dof = 3; rej.d2 = 99; rej.reject = true;
        GateTest acc = rej; acc.d2 = 1; acc.reject = false;
        PedGateRec r;
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::ACCEPTED && !r.tested && ch.idx == 1, "gate chain: the first keyframe is not gated (even with an outlier innovation)");
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::ACCEPTED && !r.tested && ch.idx == 2, "gate chain: the second keyframe is not gated");
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::REJECTED && r.tested && ch.idx == 2 && ch.consecRej == 1, "gate chain: the third keyframe is gated and rejected");
        r = GateStep(P, ch, true, acc, 0.4, 0);
        CHECK(r.status == PedGateRec::ACCEPTED && ch.idx == 3 && ch.consecRej == 0, "gate chain: an accepted measurement resets the rejection run");
        GateStep(P, ch, true, rej, 0.2, 0);
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::REJECTED && ch.consecRej == 2, "gate chain: two consecutive rejections do not re-initialise");
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::REINIT && ch.idx == 1 && ch.consecRej == 0, "gate chain: the third consecutive rejection re-initialises (new chain, idx = 1)");
        r = GateStep(P, ch, true, rej, 0.2, 0);
        CHECK(r.status == PedGateRec::ACCEPTED && !r.tested && ch.idx == 2, "gate chain: the new chain's second measurement is again free");
        GateTest notOk;
        r = GateStep(P, ch, false, notOk, 0.2, 0);
        CHECK(r.status == PedGateRec::ACCEPTED && !r.tested, "gate chain: no written-back predecessor -> accepted untested");
    }
    PedestrianParams::Get() = PedestrianParams();
}

// ---- P9-C3c: midpoint floor contact (image-space residual), gates, settings -------------------------------------------
template <class PoseV>
static void FloorPxTests(const char *tag)
{
    const double fx = 415.7, cx = 360.0, cy = 240.0, zf = 0.2, dv = 0.053;
    const Eigen::Matrix3d Rwc0 = (Eigen::Matrix3d() << 0, 0, 1, -1, 0, 0, 0, -1, 0).finished();
    const Eigen::Matrix3d Rwc = Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitY()).toRotationMatrix() * Rwc0;
    const Eigen::Vector3d C(0.3, -0.2, 1.7);
    const Eigen::Matrix3d Rcw = Rwc.transpose();
    const Eigen::Vector3d tcw = -Rcw * C;
    PoseV *pose = MakePose<PoseV>(Rcw, tcw);
    const double u = 372.0, v = 330.0;
    VertexPedState state;
    Vec6 x;
    x << 3.1, -0.15, 1.15, 0.2, 0.1, 0.0;
    state.setEstimate(x);
    EdgePedFloorPx<PoseV> A(fx, fx, cx, cy, u, v, 0, zf, dv, /*poseGradient=*/true);
    A.setVertex(0, &state);
    A.setVertex(1, pose);
    A.computeError();
    const Eigen::Vector3d Xc = Rcw * Eigen::Vector3d(3.1, -0.15, zf + dv) + tcw;
    CHECK(std::abs(A.error()(0) - (u - (fx * Xc(0) / Xc(2) + cx))) < 1e-12 && std::abs(A.error()(1) - (v - (fx * Xc(1) / Xc(2) + cy))) < 1e-12,
          std::string("floor px A' [") + tag + "]: residual = contact pixel - pi(R (p_x, p_y, z_f + delta_v) + t)");
    CheckEdge(&A, std::string("floor px A' (pose gradient) [") + tag + "]");
    CHECK(Analytic(&A, 0).col(2).cwiseAbs().maxCoeff() == 0.0 && Analytic(&A, 0).template rightCols<3>().cwiseAbs().maxCoeff() == 0.0, std::string("floor px [") + tag + "]: the root height and the velocity do not enter the factor");
    EdgePedFloorPx<PoseV> Ap(fx, fx, cx, cy, u, v, 0, zf, dv, /*poseGradient=*/false);
    Ap.setVertex(0, &state);
    Ap.setVertex(1, pose);
    CHECK(Analytic(&Ap, 1).cwiseAbs().maxCoeff() == 0.0 && (Analytic(&Ap, 0) - Analytic(&A, 0)).cwiseAbs().maxCoeff() == 0.0, std::string("floor px A' pedestrian-only [") + tag + "]: pose block exactly zero, state block unchanged");
    CHECK(NumJac(&Ap, 1).cwiseAbs().maxCoeff() > 1e-3, std::string("floor px A' pedestrian-only [") + tag + "]: the residual does depend on the pose");
    std::vector<g2o::VertexSBAPointXYZ *> pts;
    const double dz[5] = {0.03, -0.02, 0.05, -0.01, 0.0};
    for (int i = 0; i < 5; ++i)
    {
        auto *pv = new g2o::VertexSBAPointXYZ();
        pv->setEstimate(Eigen::Vector3d(2.5 + 0.3 * i, -0.4 + 0.2 * i, zf + dz[i]));
        pts.push_back(pv);
    }
    EdgePedFloorPx<PoseV> B(fx, fx, cx, cy, u, v, 5, 99.0, dv, /*poseGradient=*/true);
    B.setVertex(0, &state);
    B.setVertex(1, pose);
    for (int i = 0; i < 5; ++i)
        B.setVertex(2 + i, pts[i]);
    CHECK(std::abs(B.FloorHeight() - (zf + 0.05 / 5)) < 1e-12, std::string("floor px B' [") + tag + "]: floor height = mean z of the k points");
    CheckEdge(&B, std::string("floor px B' [") + tag + "]");
    for (int i = 0; i < 5; ++i)
        pts[i]->setEstimate(Eigen::Vector3d(2.5 + 0.3 * i, -0.4 + 0.2 * i, zf));
    A.computeError();
    B.computeError();
    CHECK((A.error() - B.error()).cwiseAbs().maxCoeff() < 1e-12 && (Analytic(&A, 0) - Analytic(&B, 0)).cwiseAbs().maxCoeff() < 1e-12 && (Analytic(&A, 1) - Analytic(&B, 1)).cwiseAbs().maxCoeff() < 1e-12,
          std::string("floor px B' == A' [") + tag + "]: same residual and state / pose Jacobians when every neighbour lies on the floor plane");
    for (auto *pv : pts)
        delete pv;
    delete pose;
}

static void FloorPxGateTests()
{
    PedestrianParams P;
    P.floorRaisedMaxM = 0.10;
    P.floorMinElevDeg = 8.0;
    P.floorNeighbours = 5;
    P.floorPlaneSigmaMaxM = 0.02;
    CHECK(ped::FloorStageA(P, 0.05, 0.0, 12.0) == 0, "floor px gates: a contact 5 cm above the global floor mode at 12 deg passes");
    CHECK(ped::FloorStageA(P, 0.101, 0.0, 12.0) == 2 && ped::FloorStageA(P, 0.099, 0.0, 12.0) == 0, "floor px gates: raised-surface rejection flips at 0.10 m above the global lowest floor mode");
    CHECK(ped::FloorStageA(P, 0.0, 0.0, 7.99) == 3 && ped::FloorStageA(P, 0.0, 0.0, 8.0) == 0, "floor px gates: the elevation gate flips at FloorMinElevDeg");
    CHECK(ped::FloorStageA(P, 0.0, 0.0, -3.0) == 3, "floor px gates: a ray above the horizon is rejected");
    CHECK(ped::FloorStageA(P, 0.5, 0.0, 2.0) == 2, "floor px gates: the raised-surface stage is decided first");
    CHECK(ped::FloorStageB(P, 4, 0.001) == 4 && ped::FloorStageB(P, 5, 0.001) == 0, "floor px B' gates: at least 5 qualifying points");
    CHECK(ped::FloorStageB(P, 20, 0.0199) == 0 && ped::FloorStageB(P, 20, 0.02) == 5, "floor px B' gates: plane scatter must be below 2 cm");
}

static void FloorPxSettingsTests()
{
    const std::string base =
        "%YAML:1.0\n---\nPedestrians.Enabled: 1\nPedestrians.RootPxSigma: 1.5\nPedestrians.LogDepthSigma: 0.031\nPedestrians.SkeletonOverStature: 0.855387\n"
        "Pedestrians.StatureFixedM: 1.7\nPedestrians.Qv: 0.1386\nPedestrians.FootprintPxSigma: 2.0\nPedestrians.T1Sigma: 0.02\nPedestrians.T2Sigma: 0.1\n"
        "Pedestrians.CRoot: 0.55\nPedestrians.CLeg: 0.55\nPedestrians.MinTrackKeyframes: 3\nPedestrians.MinStanceBoxPx: 80\nPedestrians.MinFootObservations: 2\n"
        "Pedestrians.MinLpx: 0.0\nPedestrians.HuberScale: 1.0\nPedestrians.MaskHeightM: 1.773\nPedestrians.GateCenter: -0.0043\nPedestrians.GateSigma: 0.0417\n"
        "Pedestrians.GateK: 0.0\nPedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 0\nPedestrians.Dir: /x\n";
    const std::string common = "Pedestrians.FloorRegionRadiusM: 6.0\nPedestrians.FloorMinPoints: 30\nPedestrians.FloorLowModeFraction: 0.25\nPedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.0422\nPedestrians.BiasMinContacts: 0\n"
                               "Pedestrians.FloorBinM: 0.05\nPedestrians.FloorBelowCameraM: 0.3\nPedestrians.FloorPlausM: 0.3\n";
    const std::string px = "Pedestrians.FloorMidDeltaM: 0.053\nPedestrians.FloorSigmaPxU: 6.0\nPedestrians.FloorSigmaPxV: 3.0\nPedestrians.FloorZfBiasM: 0.02\nPedestrians.FloorRaisedMaxM: 0.10\n"
                           "Pedestrians.FloorMinElevDeg: 8.0\nPedestrians.FloorPlaneSigmaMaxM: 0.02\n";
    const std::string nb = "Pedestrians.FloorNeighbours: 5\nPedestrians.FloorNeighbourRadiusM: 1.0\nPedestrians.FloorBandM: 0.05\n";
    auto cfg = [&](const std::string &extra) {
        cv::FileStorage fs(base + extra, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        return PedestrianParams::Configure(fs);
    };
    auto throws = [&](const std::string &extra) {
        try { cfg(extra); } catch (const std::runtime_error &) { return true; }
        return false;
    };
    CHECK(cfg("Pedestrians.FloorContact: regional_px\n" + common + px) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::RegionalPx && PedestrianParams::Get().floorMidDeltaM == 0.053 &&
              PedestrianParams::Get().floorZfBiasM == 0.02,
          "C3c settings: regional_px reads the midpoint keys and no range-space key");
    CHECK(throws("Pedestrians.FloorContact: regional_px\n" + common), "C3c settings: regional_px without the midpoint keys throws");
    CHECK(throws("Pedestrians.FloorContact: joint_px\n" + common + px), "C3c settings: joint_px without FloorNeighbours / radius / band throws");
    CHECK(cfg("Pedestrians.FloorContact: joint_px\n" + common + px + nb) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::JointPx && PedestrianParams::Get().floorNeighbours == 5, "C3c settings: joint_px");
    CHECK(cfg("Pedestrians.FloorContact: shadow\n" + common + px + nb) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Shadow, "C3c settings: shadow");
    CHECK(cfg("Pedestrians.FloorContact: none\nPedestrians.TrackBias: 0\n") && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::None, "C3c settings: none reads no floor key");
    // P9-M: Pedestrians.TrackBias is required in every floor mode and switches b_j independently of FloorContact
    CHECK(throws("Pedestrians.FloorContact: none\n"), "P9-M settings: a missing TrackBias throws (mode none)");
    CHECK(throws("Pedestrians.FloorContact: none\nPedestrians.TrackBias: 2\n"), "P9-M settings: TrackBias other than 0 / 1 throws");
    CHECK(throws("Pedestrians.FloorContact: none\nPedestrians.TrackBias: 1\n"), "P9-M settings: TrackBias 1 without BiasSigma / BiasMinContacts throws");
    CHECK(cfg("Pedestrians.FloorContact: none\nPedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.0422\nPedestrians.BiasMinContacts: 0\n") && PedestrianParams::Get().trackBias &&
              PedestrianParams::Get().biasSigma == 0.0422 && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::None,
          "P9-M settings: mode none with TrackBias 1 reads the bias keys (arm ON+b)");
    // P9-C5 levels: every calibrated key is required, no defaults
    const std::string lvNoBias = "Pedestrians.FloorMidDeltaM: 0.053\nPedestrians.FloorSigmaPxU: 6.0\nPedestrians.FloorSigmaPxV: 3.0\n"
                                 "Pedestrians.LevelSigmaA: 0.05\nPedestrians.LevelSigmaPt: 0.03\nPedestrians.LevelSMax: 0.2\nPedestrians.FootGateTau: 0.08\n";
    const std::string lv = lvNoBias + "Pedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.0422\nPedestrians.BiasMinContacts: 0\n";
    CHECK(cfg("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: off\nPedestrians.TrackBias: 0\n" + lvNoBias) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Levels &&
              !PedestrianParams::Get().trackBias,
          "P9-M settings: levels with TrackBias 0 needs no bias key (arm LEV-b)");
    CHECK(cfg("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: off\n" + lv) && PedestrianParams::Get().trackBias, "P9-M settings: levels with TrackBias 1 (arm LEV)");
    CHECK(cfg("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: off\n" + lv) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Levels &&
              !PedestrianParams::Get().platformHeight && PedestrianParams::Get().levelSigmaA == 0.05 && PedestrianParams::Get().levelSMax == 0.2 && PedestrianParams::Get().footGateTau == 0.08,
          "C5 settings: levels, platform off");
    CHECK(cfg("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: on\nPedestrians.PlatformHeightM: 1.4895\nPedestrians.PlatformSigmaM: 0.036\n" + lv) &&
              PedestrianParams::Get().platformHeight && PedestrianParams::Get().platformHeightM == 1.4895 && PedestrianParams::Get().platformSigmaM == 0.036,
          "C5 settings: levels, platform on reads h_cam and sigma_h");
    CHECK(cfg("Pedestrians.FloorContact: levels_shadow\nPedestrians.PlatformHeight: off\n" + lv) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::LevelsShadow, "C5 settings: levels_shadow");
    CHECK(cfg("Pedestrians.FloorContact: levels_platform\nPedestrians.PlatformHeightM: 1.4895\nPedestrians.PlatformSigmaM: 0.036\n" + lv) && PedestrianParams::Get().floorMode == PedestrianParams::FloorMode::Levels &&
              PedestrianParams::Get().platformHeight && PedestrianParams::Get().platformHeightM == 1.4895,
          "C5 settings: levels_platform = levels with the platform prior on");
    CHECK(throws("Pedestrians.FloorContact: levels_platform\n" + lv), "C5 settings: levels_platform without PlatformHeightM / PlatformSigmaM throws");
    CHECK(throws("Pedestrians.FloorContact: levels_platform\nPedestrians.PlatformHeight: on\nPedestrians.PlatformHeightM: 1.4895\nPedestrians.PlatformSigmaM: 0.036\n" + lv), "C5 settings: levels_platform with a PlatformHeight key throws");
    CHECK(throws("Pedestrians.FloorContact: levels\n" + lv), "C5 settings: levels without PlatformHeight throws");
    CHECK(throws("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: on\n" + lv), "C5 settings: PlatformHeight on without h_cam / sigma_h throws");
    CHECK(throws("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: maybe\n" + lv), "C5 settings: an unknown PlatformHeight value throws");
    for (const char *key : {"LevelSigmaA", "LevelSigmaPt", "LevelSMax", "FootGateTau"})
    {
        std::string cut = lv;
        const size_t a = cut.find(std::string("Pedestrians.") + key + ":");
        cut.erase(a, cut.find('\n', a) - a + 1);
        CHECK(throws("Pedestrians.FloorContact: levels\nPedestrians.PlatformHeight: off\n" + cut), std::string("C5 settings: levels without ") + key + " throws (calibrated, no default)");
    }
    PedestrianParams::Get() = PedestrianParams();
}

// ---- P9-C5: floor-level factors F1 (contact), F2 (point on level), F3 (platform height) -------------------------------
template <class PoseV>
static void LevelTests(const char *tag)
{
    const double fx = 415.7, fy = 413.2, cx = 360.0, cy = 240.0, zl = 0.2, delta = 0.053;
    const Eigen::Matrix3d Rwc0 = (Eigen::Matrix3d() << 0, 0, 1, -1, 0, 0, 0, -1, 0).finished();
    const Eigen::Matrix3d Rwc = Eigen::AngleAxisd(0.21, Eigen::Vector3d::UnitY()).toRotationMatrix() * Rwc0;
    const Eigen::Vector3d C(0.3, -0.2, 1.7);
    const Eigen::Matrix3d Rcw = Rwc.transpose();
    PoseV *pose = MakePose<PoseV>(Rcw, -Rcw * C);
    VertexPedState state;
    Vec6 x;
    x << 3.1, -0.15, 1.15, 0.2, 0.1, 0.0;
    state.setEstimate(x);
    VertexFloorLevel lvl;
    lvl.setEstimate(zl);

    // F1: the residual vanishes when the pixel is the projection of (p_x, p_y, z_l + delta); Jacobians agree with central differences
    const Eigen::Vector3d X = Rcw * Eigen::Vector3d(3.1, -0.15, zl + delta) + (-Rcw * C);
    const double u = fx * X(0) / X(2) + cx, v = fy * X(1) / X(2) + cy;
    EdgePedLevelPx<PoseV> f1(fx, fy, cx, cy, u + 4.0, v - 3.0, delta);
    f1.setVertex(0, &state);
    f1.setVertex(1, pose);
    f1.setVertex(2, &lvl);
    f1.computeError();
    CHECK(std::abs(f1.error()(0) - 4.0) < 1e-9 && std::abs(f1.error()(1) + 3.0) < 1e-9, std::string("F1 level contact [") + tag + "]: e = contact pixel - pi(F), F = (p_x, p_y, z_l + delta_v)");
    CheckEdge(&f1, std::string("F1 level contact [") + tag + "]");
    CHECK(Analytic(&f1, 2).cwiseAbs().maxCoeff() > 0.1, std::string("F1 level contact [") + tag + "]: the level block is non-trivial");
    lvl.setEstimate(zl + 0.3);
    CheckEdge(&f1, std::string("F1 level contact, other level [") + tag + "]");

    // F2: e = z_point - z_l
    g2o::VertexSBAPointXYZ pt;
    pt.setEstimate(Eigen::Vector3d(1.0, 2.0, 0.27));
    lvl.setEstimate(zl);
    EdgePedPointOnLevel f2;
    f2.setVertex(0, &pt);
    f2.setVertex(1, &lvl);
    f2.setMeasurement(0.0);
    f2.computeError();
    CHECK(std::abs(f2.error()(0) - 0.07) < 1e-12, std::string("F2 point on level [") + tag + "]: e = z_point - z_l");
    CheckEdge(&f2, std::string("F2 point on level [") + tag + "]");

    // F3: e = C_z - z_l - h_cam
    EdgePedPlatformHeight<PoseV> f3;
    f3.setVertex(0, pose);
    f3.setVertex(1, &lvl);
    f3.setMeasurement(1.4895);
    f3.computeError();
    CHECK(std::abs(f3.error()(0) - (1.7 - zl - 1.4895)) < 1e-12, std::string("F3 platform height [") + tag + "]: e = C_z - z_l - h_cam");
    CheckEdge(&f3, std::string("F3 platform height [") + tag + "]");
    delete pose;
}

// 29 Nov anchor v2 gates: selection (AnchorV2Select) and the exact ray / horizontal-plane depth transfer (AnchorV2Depth, EdgePedScaleAnchorV2)
template <class PoseV>
static void AnchorV2Tests(const char *tag)
{
    const std::string T = std::string(" [") + tag + "]";
    // camera looking along world +y, pitched down 10 deg; camera frame x right, y down, z forward; world z up
    const double th = 10.0 * M_PI / 180.0, fx = 415.7, fy = 415.7, cx = 360.0, cy = 240.0;
    Eigen::Matrix3d Rwc_level;
    Rwc_level.col(0) = Eigen::Vector3d(1, 0, 0);
    Rwc_level.col(1) = Eigen::Vector3d(0, 0, -1);
    Rwc_level.col(2) = Eigen::Vector3d(0, 1, 0);
    Eigen::Matrix3d Rx;
    Rx << 1, 0, 0, 0, std::cos(th), std::sin(th), 0, -std::sin(th), std::cos(th);
    const Eigen::Matrix3d Rwc = Rwc_level * Rx;
    const Eigen::Vector3d Cw(0.3, -0.2, 1.6); // floor z = 0
    const Eigen::Matrix3d Rcw = Rwc.transpose();
    const Eigen::Vector3d tcw = -Rcw * Cw;
    CHECK(Rwc.col(2)(2) < 0 && std::abs(std::asin(-Rwc.col(2)(2)) - th) < 1e-12, "anchor v2: synthetic camera pitched 10 deg down" + T);
    auto proj = [&](const Eigen::Vector3d &X, double &u, double &v) {
        const Eigen::Vector3d Xc = Rcw * X + tcw;
        u = fx * Xc(0) / Xc(2) + cx;
        v = fy * Xc(1) / Xc(2) + cy;
        return Xc(2);
    };
    // (1) exact transfer on the pitched camera; the old level-camera row transfer's error is printed
    {
        const Eigen::Vector3d F(0.7, 6.0, 0.0), Pf(0.95, 6.6, 0.0); // the foot and a floor point next to it, both on z = 0
        double uf, vf, up, vp;
        const double zF = proj(F, uf, vf), zP = proj(Pf, up, vp);
        const Eigen::Vector3d dc((uf - cx) / fx, (vf - cy) / fy, 1.0);
        const double zNew = AnchorV2Depth(Rcw, tcw, dc, Pf), zOld = zP * (vp - cy) / (vf - cy);
        CHECK(std::abs(zNew - zF) < 1e-9 * zF, "anchor v2: transfer exact on a 10 deg pitched camera" + T);
        std::cout << "info: anchor v2" << T << ": foot depth " << zF << " m; v2 transfer " << zNew << " (error " << (zNew / zF - 1) * 100 << " %); old row transfer " << zOld
                  << " (error " << (zOld / zF - 1) * 100 << " %)" << std::endl;
        PoseV *pose = MakePose<PoseV>(Rcw, tcw);
        g2o::VertexSBAPointXYZ pt;
        pt.setEstimate(Pf);
        EdgePedScaleAnchorV2<PoseV> e;
        e.dc = dc;
        e.setVertex(0, &pt);
        e.setVertex(1, pose);
        e.setMeasurement(std::log(zF));
        e.computeError();
        CHECK(std::abs(e.error()(0)) < 1e-9, "anchor v2 edge: zero at the true foot depth" + T);
        e.setMeasurement(std::log(zF) + 0.2);
        CheckEdge(&e, "anchor v2 edge (pitched camera)" + T);
        // a map shrunk by s about the camera gives e = log s
        PoseV *pose2 = MakePose<PoseV>(Rcw, tcw * 0.87);
        g2o::VertexSBAPointXYZ pt2;
        pt2.setEstimate(Pf * 0.87);
        EdgePedScaleAnchorV2<PoseV> e2;
        e2.dc = dc;
        e2.setVertex(0, &pt2);
        e2.setVertex(1, pose2);
        e2.setMeasurement(std::log(zF));
        e2.computeError();
        CHECK(std::abs(e2.error()(0) - std::log(0.87)) < 1e-9, "anchor v2 edge: a map too small by s gives e = log s" + T);
        // random pose: Jacobians
        const Eigen::Matrix3d R = RandRot();
        PoseV *pr = MakePose<PoseV>(R, V3(0.5));
        g2o::VertexSBAPointXYZ pp;
        pp.setEstimate(R.transpose() * (Eigen::Vector3d(0.4, 0.9, 6.0) - V3(0.5)));
        EdgePedScaleAnchorV2<PoseV> e3;
        e3.dc = Eigen::Vector3d(0.05, 0.2, 1.0);
        e3.setVertex(0, &pp);
        e3.setVertex(1, pr);
        e3.setMeasurement(1.7);
        CheckEdge(&e3, "anchor v2 edge (random pose)" + T);
        // 30 Nov v2.1 residual gate on the pitched camera: |e| 0.6 -> no edge, 0.4 -> edge (gate 0.5); gate 0 -> always an edge (= v2)
        for (const double de : {0.6, -0.6, 0.4, -0.4, 3.0})
        {
            e.setMeasurement(std::log(zF) - de);
            e.computeError();
            CHECK(std::abs(e.error()(0) - de) < 1e-9, "anchor v2.1 gate: e = log z_map - log z_metric" + T);
            CHECK(ped::AnchorGatePass(e.error()(0), 0.5) == (std::abs(de) < 0.5), std::string("anchor v2.1 gate 0.5: |e| ") + std::to_string(std::abs(de)) + (std::abs(de) < 0.5 ? " -> edge" : " -> no edge") + T);
            CHECK(ped::AnchorGatePass(e.error()(0), 0.0), std::string("anchor v2.1 gate 0 (off): |e| ") + std::to_string(std::abs(de)) + " -> edge, as v2" + T);
        }
    }
    if (std::string(tag) != "SE3")
        return;
    // selection: one call, camera at height 1.6 over the floor z = 0; observation rays to feet on the floor
    auto ray = [&](const Eigen::Vector3d &F) { return ped::AnchorV2Obs{Cw, (F - Cw).normalized()}; };
    const std::vector<Eigen::Vector3d> feet = {{-0.8, 5.0, 0}, {0.4, 7.0, 0}, {1.5, 9.0, 0}, {0.2, 4.0, 0}};
    {
        // (2) a candidate 0.8 m above the floor is rejected: for observation 3 the point nearest its ray sits on the ray 0.8 m above the floor
        std::vector<ped::AnchorV2Obs> ob;
        for (const auto &F : feet)
            ob.push_back(ray(F));
        std::vector<ped::AnchorV2Pt> pts = {{10, feet[0] + Eigen::Vector3d(0.05, 0.1, 0)}, {11, feet[1] + Eigen::Vector3d(-0.1, 0.1, 0)}, {12, feet[2] + Eigen::Vector3d(0.1, -0.2, 0)}};
        const double tUp = (0.8 - Cw(2)) / (feet[3] - Cw).normalized()(2);
        pts.push_back({13, Cw + tUp * (feet[3] - Cw).normalized()}); // on the ray, z = 0.8
        pts.push_back({14, feet[3] + Eigen::Vector3d(0.12, 0.15, 0)}); // floor, near the foot but farther from the ray
        pts.push_back({15, Cw + Eigen::Vector3d(0, 3, 0.5)});          // above the camera: never a candidate
        std::vector<ped::AnchorV2Pt> sp;
        const ped::AnchorV2Sel S = ped::AnchorV2Select(ob, pts, 0.05, 0.1, 3, &sp);
        CHECK(S.nCand == 4 && std::abs(S.hFloor) < 1e-12, "anchor v2 select: 4 candidates, floor median 0" + T);
        CHECK(S.cand[3] >= 0 && sp[S.cand[3]].id == 13 && S.accepted[3] < 0, "anchor v2 select: candidate 0.8 m above the floor rejected" + T);
        CHECK(S.accepted[0] >= 0 && S.accepted[1] >= 0 && S.accepted[2] >= 0 && sp[S.accepted[0]].id == 10 && sp[S.accepted[1]].id == 11 && sp[S.accepted[2]].id == 12,
              "anchor v2 select: floor candidates accepted" + T);
    }
    {
        // (3) an observation whose old floor point (the keyframe's own map point id 99, the R16 median choice) is not a vertex of this BA gets a current vertex: the vertex list
        // given to the selection (= this BA's vertices) does not contain 99, and the floor vertex 21 next to the foot qualifies
        std::vector<ped::AnchorV2Obs> ob = {ray(feet[0]), ray(feet[1]), ray(feet[2])};
        std::vector<ped::AnchorV2Pt> pts = {{20, feet[0] + Eigen::Vector3d(0.1, 0, 0)}, {21, feet[1] + Eigen::Vector3d(0, 0.2, 0)}, {22, feet[2] + Eigen::Vector3d(-0.1, 0.1, 0)}};
        std::vector<ped::AnchorV2Pt> sp;
        const ped::AnchorV2Sel S = ped::AnchorV2Select(ob, pts, 0.05, 0.1, 3, &sp);
        bool no99 = true;
        for (const auto &q : sp)
            no99 = no99 && q.id != 99;
        CHECK(no99 && S.accepted[1] >= 0 && sp[S.accepted[1]].id == 21, "anchor v2 select: old floor point not a vertex -> a current vertex is chosen" + T);
    }
    {
        // (4) fewer than 3 candidates: no edge; also when a third observation has no point near its ray
        std::vector<ped::AnchorV2Obs> ob = {ray(feet[0]), ray(feet[1])};
        std::vector<ped::AnchorV2Pt> pts = {{30, feet[0]}, {31, feet[1]}};
        const ped::AnchorV2Sel S = ped::AnchorV2Select(ob, pts);
        CHECK(S.nCand == 2 && S.accepted[0] < 0 && S.accepted[1] < 0, "anchor v2 select: 2 candidates -> no edge" + T);
        ob.push_back(ray(feet[2]));
        pts.push_back({32, feet[2] + Eigen::Vector3d(2.0, 0, 0)}); // 2 m from the ray at ~9 m range: outside 0.05 x range
        const ped::AnchorV2Sel S2 = ped::AnchorV2Select(ob, pts);
        CHECK(S2.nCand == 2 && S2.cand[2] < 0 && S2.accepted[0] < 0 && S2.accepted[1] < 0, "anchor v2 select: 3 observations, 2 candidates -> no edge" + T);
        pts.push_back({33, feet[2] + Eigen::Vector3d(0.1, 0.1, 0)});
        const ped::AnchorV2Sel S3 = ped::AnchorV2Select(ob, pts);
        CHECK(S3.nCand == 3 && S3.accepted[0] >= 0 && S3.accepted[1] >= 0 && S3.accepted[2] >= 0, "anchor v2 select: 3 candidates -> edges" + T);
    }
}

// 1 Dec integrated build (p9-final2-cand): ScaleAnchorV22 selection and edge, VelocityPrior edge, GraphDump error-buffer restore, settings of the four keys
template <class PoseV>
static void Final2Tests(const char *tag)
{
    const std::string T = std::string(" [") + tag + "]";
    const double th = 10.0 * M_PI / 180.0, fx = 415.7, fy = 415.7, cx = 360.0, cy = 240.0;
    Eigen::Matrix3d Rwc_level;
    Rwc_level.col(0) = Eigen::Vector3d(1, 0, 0);
    Rwc_level.col(1) = Eigen::Vector3d(0, 0, -1);
    Rwc_level.col(2) = Eigen::Vector3d(0, 1, 0);
    Eigen::Matrix3d Rx;
    Rx << 1, 0, 0, 0, std::cos(th), std::sin(th), 0, -std::sin(th), std::cos(th);
    const Eigen::Matrix3d Rwc = Rwc_level * Rx, Rcw = Rwc.transpose();
    const Eigen::Vector3d Cw(0.3, -0.2, 1.6), tcw = -Rcw * Cw;
    const Eigen::Vector3d F(0.7, 6.0, 0.0); // the foot on the floor z = 0
    const Eigen::Vector3d Fc = Rcw * F + tcw;
    const Eigen::Vector3d dc(Fc(0) / Fc(2), Fc(1) / Fc(2), 1.0);
    const Eigen::Vector3d d = (Rwc * dc).normalized();
    const double along0 = (F - Cw).dot(d); // expected along-ray distance of the foot (s = 1)
    // (1) v2.2 selection: a point 6 m beyond the foot along the ray is rejected; one at 1.1 x the stature distance (and 0.3 m off the ray) is accepted as the candidate
    {
        const Eigen::Vector3d side = d.cross(Eigen::Vector3d(0, 0, 1)).normalized();
        const Eigen::Vector3d Pbeyond = Cw + d * (along0 + 6.0), P11 = Cw + d * (1.1 * along0) + 0.3 * side;
        std::vector<AnchorV2Obs> obs{{Cw, d}};
        std::vector<AnchorV2Pt> only{{7, Pbeyond}};
        AnchorV2Sel S1 = AnchorV22Select(obs, {along0}, only, 0.5, 0.3, 0.1, 1);
        CHECK(S1.cand[0] < 0, "v2.2 selection: a point 6 m beyond the foot is rejected" + T);
        AnchorV2Sel S0 = AnchorV2Select(obs, only, 0.05, 0.1, 1);
        CHECK(S0.cand[0] >= 0, "v2.2 selection: v2 would have taken that point (the case v2.2 removes)" + T);
        std::vector<AnchorV2Pt> both{{7, Pbeyond}, {9, P11}};
        std::vector<AnchorV2Pt> sorted;
        AnchorV2Sel S2 = AnchorV22Select(obs, {along0}, both, 0.5, 0.3, 0.1, 1, &sorted);
        CHECK(S2.cand[0] >= 0 && sorted[S2.cand[0]].id == 9, "v2.2 selection: the point at 1.1 x the stature distance, 0.3 m off the ray, is the candidate" + T);
        std::vector<AnchorV2Pt> far{{9, Cw + d * (1.1 * along0) + 0.6 * side}};
        CHECK(AnchorV22Select(obs, {along0}, far, 0.5, 0.3, 0.1, 1).cand[0] < 0, "v2.2 selection: 0.6 m off the ray is rejected (perp <= 0.5 m)" + T);
        std::vector<AnchorV2Pt> shortp{{9, Cw + d * (0.65 * along0)}};
        CHECK(AnchorV22Select(obs, {along0}, shortp, 0.5, 0.3, 0.1, 1).cand[0] < 0, "v2.2 selection: 0.65 x the stature distance is rejected (+-30 %)" + T);
    }
    // (2) v2.2 edge: unary on the pose, zero at the true foot depth, log s for a map scaled by s about the world origin with the point scaled too, Jacobian vs numeric
    {
        PoseV *pose = MakePose<PoseV>(Rcw, tcw);
        const Eigen::Vector3d Pf(0.95, 6.6, 0.0);
        EdgePedScaleAnchorV22<PoseV> e;
        e.dc = dc;
        e.X = Pf;
        e.setVertex(0, pose);
        e.setMeasurement(std::log(Fc(2)));
        e.computeError();
        CHECK(std::abs(e.error()(0)) < 1e-9, "v2.2 edge: zero at the true foot depth" + T);
        CHECK(e.vertices().size() == 1, "v2.2 edge: one vertex (the pose); the point is a constant" + T);
        PoseV *pose2 = MakePose<PoseV>(Rcw, tcw * 0.87);
        EdgePedScaleAnchorV22<PoseV> e2;
        e2.dc = dc;
        e2.X = Pf * 0.87;
        e2.setVertex(0, pose2);
        e2.setMeasurement(std::log(Fc(2)));
        e2.computeError();
        CHECK(std::abs(e2.error()(0) - std::log(0.87)) < 1e-9, "v2.2 edge: a map too small by s gives e = log s" + T);
        e.setMeasurement(std::log(Fc(2)) + 0.2);
        CheckEdge(&e, "v2.2 edge (pitched camera)" + T);
        // equals the pose block of the v2 edge at the same point
        g2o::VertexSBAPointXYZ pt;
        pt.setEstimate(Pf);
        EdgePedScaleAnchorV2<PoseV> ev2;
        ev2.dc = dc;
        ev2.setVertex(0, &pt);
        ev2.setVertex(1, pose);
        ev2.setMeasurement(std::log(Fc(2)) + 0.2);
        ev2.computeError();
        e.computeError();
        CHECK(std::abs(ev2.error()(0) - e.error()(0)) < 1e-12 && (Analytic(&ev2, 1) - Analytic(&e, 0)).cwiseAbs().maxCoeff() < 1e-12,
              "v2.2 edge: error and pose Jacobian equal the v2 edge's pose block" + T);
        const Eigen::Matrix3d R = RandRot();
        PoseV *pr = MakePose<PoseV>(R, V3(0.5));
        EdgePedScaleAnchorV22<PoseV> e3;
        e3.dc = Eigen::Vector3d(0.05, 0.2, 1.0);
        e3.X = R.transpose() * (Eigen::Vector3d(0.4, 0.9, 6.0) - V3(0.5));
        e3.setVertex(0, pr);
        e3.setMeasurement(1.7);
        CheckEdge(&e3, "v2.2 edge (random pose)" + T);
    }
}

static void Final2OtherTests()
{
    // (3) velocity prior: e = v; Jacobian [0 | I]; information diag(1/sh^2, 1/sh^2, 1/sz^2)
    {
        VertexPedState s;
        Vec6 x;
        x << 1.0, -2.0, 0.5, 0.3, -0.4, 0.05;
        s.setEstimate(x);
        EdgePedVelPrior e;
        e.setVertex(0, &s);
        e.setMeasurement(Eigen::Vector3d::Zero());
        e.setInformation(Eigen::Vector3d(1 / (0.791 * 0.791), 1 / (0.791 * 0.791), 1 / (0.174 * 0.174)).asDiagonal());
        e.computeError();
        CHECK((e.error() - Eigen::Vector3d(0.3, -0.4, 0.05)).cwiseAbs().maxCoeff() < 1e-15, "velocity prior: error = state velocity");
        CHECK(std::abs(e.chi2() - (0.09 + 0.16) / (0.791 * 0.791) - 0.0025 / (0.174 * 0.174)) < 1e-12, "velocity prior: chi2 with the h / z widths");
        CheckEdge(&e, "velocity prior");
        const Eigen::MatrixXd J = Analytic(&e, 0);
        CHECK(J.leftCols(3).cwiseAbs().maxCoeff() == 0.0 && (J.rightCols(3) - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() == 0.0, "velocity prior: Jacobian [0 | I]");
    }
    // (4) graph dump: the error buffer of an edge is left exactly as it was; werr = sqrt(chi2)
    {
        VertexPedState s;
        Vec6 x;
        x << 0, 0, 0, 0.3, -0.4, 0.05;
        s.setEstimate(x);
        EdgePedVelPrior e;
        e.setVertex(0, &s);
        e.setInformation(Eigen::Matrix3d::Identity() * 4.0);
        e.error() = Eigen::Vector3d(7.0, 8.0, 9.0); // a stale value, as g2o may leave after a rejected step
        float werr = 0, w = 0;
        gdump::EdgeErr(&e, werr, w);
        CHECK(e.error() == Eigen::Vector3d(7.0, 8.0, 9.0), "graph dump: the edge's error buffer is restored bit-exactly");
        CHECK(std::abs(werr - static_cast<float>(std::sqrt(4.0 * (0.09 + 0.16 + 0.0025)))) < 1e-6 && w == 1.f, "graph dump: whitened error and weight (no kernel)");
        auto *rk = new g2o::RobustKernelHuber();
        rk->setDelta(0.5);
        e.setRobustKernel(rk);
        gdump::EdgeErr(&e, werr, w);
        CHECK(w > 0.f && w < 1.f && e.error() == Eigen::Vector3d(7.0, 8.0, 9.0), "graph dump: Huber weight < 1 outside the threshold, buffer restored");
        CHECK(!gdump::On(), "graph dump: off unless Debug.GraphDump is 1");
    }
    // (5) settings of the four keys
    {
        const std::string base =
            "%YAML:1.0\n---\nPedestrians.Enabled: 1\nPedestrians.RootPxSigma: 1.5\nPedestrians.LogDepthSigma: 0.031\nPedestrians.SkeletonOverStature: 0.9027\n"
            "Pedestrians.StatureFixedM: 1.7\nPedestrians.Qv: 0.1386\nPedestrians.FootprintPxSigma: 2.0\nPedestrians.T1Sigma: 0.02\nPedestrians.T2Sigma: 0.1\n"
            "Pedestrians.CRoot: 0.55\nPedestrians.CLeg: 0.55\nPedestrians.MinTrackKeyframes: 3\nPedestrians.MinStanceBoxPx: 80\nPedestrians.MinFootObservations: 2\n"
            "Pedestrians.MinLpx: 0.0\nPedestrians.HuberScale: 1.0\nPedestrians.MaskHeightM: 1.773\nPedestrians.GateCenter: -0.0043\nPedestrians.GateSigma: 0.0417\n"
            "Pedestrians.GateK: 0.0\nPedestrians.MotionPrior: isotropic\nPedestrians.InnovGate: 0\nPedestrians.Dir: /x\nPedestrians.FloorContact: none\nPedestrians.TrackBias: 0\n";
        auto cfg = [&](const std::string &extra) {
            cv::FileStorage fs(base + extra, cv::FileStorage::READ | cv::FileStorage::MEMORY);
            return PedestrianParams::Configure(fs);
        };
        auto throws = [&](const std::string &extra) {
            try { cfg(extra); } catch (const std::runtime_error &) { return true; }
            return false;
        };
        const std::string a2 = "Pedestrians.ScaleAnchor: 1\nPedestrians.ScaleAnchorSigma: 0.05\nPedestrians.ScaleAnchorFloorV2: 1\n";
        CHECK(cfg(a2) && !PedestrianParams::Get().scaleAnchorV22 && !PedestrianParams::Get().velocityPrior && !PedestrianParams::Get().scaleAnchorLogOnly,
              "settings: the new keys are off when absent");
        CHECK(cfg(a2 + "Pedestrians.ScaleAnchorV22: 0\nPedestrians.VelocityPrior: 0\n") && !PedestrianParams::Get().scaleAnchorV22 && !PedestrianParams::Get().velocityPrior,
              "settings: keys written as 0 are off");
        CHECK(cfg(a2 + "Pedestrians.ScaleAnchorV22: 1\n") && PedestrianParams::Get().scaleAnchorV22, "settings: ScaleAnchorV22 1 with ScaleAnchor 1 and FloorV2 1");
        CHECK(throws("Pedestrians.ScaleAnchorV22: 1\n"), "settings: ScaleAnchorV22 without ScaleAnchor throws");
        CHECK(throws(a2 + "Pedestrians.ScaleAnchorV22: 1\nPedestrians.ScaleAnchorGate: 0.5\n"), "settings: ScaleAnchorV22 with the v2.1 gate throws");
        CHECK(throws(a2 + "Pedestrians.VelocityPrior: 1\n"), "settings: VelocityPrior 1 requires its widths");
        CHECK(cfg(a2 + "Pedestrians.VelocityPrior: 1\nPedestrians.VelocityPriorSigmaH: 0.791\nPedestrians.VelocityPriorSigmaZ: 0.174\n") && PedestrianParams::Get().velocityPrior &&
                  PedestrianParams::Get().velPriorSigmaH == 0.791 && PedestrianParams::Get().velPriorSigmaZ == 0.174,
              "settings: VelocityPrior widths read");
        CHECK(cfg("Pedestrians.ScaleAnchorLogOnly: 1\n") && PedestrianParams::Get().scaleAnchorLogOnly && PedestrianParams::Get().scaleAnchorGate == 0.5 &&
                  PedestrianParams::Get().scaleAnchorFloorV2 && !PedestrianParams::Get().scaleAnchor,
              "settings: LogOnly with ScaleAnchor 0 runs the v2.1 path with gate 0.5, no edge");
        CHECK(throws(a2 + "Pedestrians.ScaleAnchorLogOnly: 1\n"), "settings: LogOnly with ScaleAnchor 1 throws");
        cv::FileStorage g0("%YAML:1.0\n---\nDebug.GraphDump: 0\n", cv::FileStorage::READ | cv::FileStorage::MEMORY);
        gdump::Configure(g0);
        CHECK(!gdump::On(), "settings: Debug.GraphDump 0 is off");
        PedestrianParams::Get() = PedestrianParams();
    }
}

// 1 Dec 13:55 track stitching: the decision rule (exactly one candidate passes) and the key
static void StitchTests()
{
    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    const Eigen::Vector3d t = Eigen::Vector3d::Zero();
    const double fx = 400, fy = 400, cx = 320, cy = 240;
    StitchCand a;
    a.chain = 5; a.raw = 5; a.tLast = 0.0; a.p = Eigen::Vector3d(0, 0, 5); a.v = Eigen::Vector3d(1, 0, 0); // predicted at t = 1: (1, 0, 5) -> pixel (400, 240)
    int n = -1;
    std::vector<StitchEval> ev;
    CHECK(StitchDecide({a}, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 5.1, &n, &ev) == 0 && n == 1 && ev.size() == 1 && ev[0].pass(), "stitch: one candidate inside both gates links");
    CHECK(std::abs(ev[0].imgDist - std::sqrt(5.0)) < 1e-9 && std::abs(ev[0].logDepth - std::log(5.1 / 5.0)) < 1e-12 && std::abs(ev[0].dt - 1.0) < 1e-12, "stitch: prediction p + v dt, image distance and log depth ratio");
    StitchCand b = a;
    b.chain = 7; b.raw = 7; b.p = Eigen::Vector3d(0.02, 0, 5.05);
    CHECK(StitchDecide({a, b}, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 5.1, &n) == -1 && n == 2, "stitch: two passing candidates do not link");
    StitchCand far = b;
    far.p = Eigen::Vector3d(3, 0, 5); // predicted (4, 0, 5) -> pixel 640: far outside 0.5 x 100 px
    CHECK(StitchDecide({a, far}, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 5.1, &n) == 0 && n == 1, "stitch: one of two candidates passes -> links that one");
    ev.clear();
    CHECK(StitchDecide({a}, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 7.0, &n, &ev) == -1 && n == 0 && ev[0].imgOk && !ev[0].depthOk, "stitch: depth gate fails (|log(7/5)| = 0.34 > 0.3) -> no link");
    CHECK(StitchTest(a, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 5.0 * std::exp(0.299)).depthOk && !StitchTest(a, 1.0, R, t, fx, fy, cx, cy, 402, 241, 100, 5.0 * std::exp(0.301)).depthOk, "stitch: depth gate at 0.3");
    ev.clear();
    CHECK(StitchDecide({a}, 1.0, R, t, fx, fy, cx, cy, 460, 240, 100, 5.0, &n, &ev) == -1 && !ev[0].imgOk && ev[0].depthOk, "stitch: image gate fails (60 px > 50 px) -> no link");
    StitchCand old = a;
    old.tLast = -1.5; old.v.setZero(); old.p = Eigen::Vector3d(1, 0, 5);
    CHECK(StitchDecide({old}, 1.0, R, t, fx, fy, cx, cy, 400, 240, 100, 5.0, &n) == -1 && n == 0 && !StitchTest(old, 1.0, R, t, fx, fy, cx, cy, 400, 240, 100, 5.0).inGap, "stitch: a gap of 2.5 s > 2.0 s is no candidate");
    old.tLast = -1.0;
    CHECK(StitchDecide({old}, 1.0, R, t, fx, fy, cx, cy, 400, 240, 100, 5.0, &n) == 0, "stitch: a gap of exactly 2.0 s is a candidate");
    StitchCand behind = a;
    behind.p = Eigen::Vector3d(0, 0, -5); behind.v.setZero();
    CHECK(StitchDecide({behind}, 1.0, R, t, fx, fy, cx, cy, 320, 240, 100, 5.0, &n) == -1 && n == 0, "stitch: prediction behind the camera does not pass");
    CHECK(StitchDecide({}, 1.0, R, t, fx, fy, cx, cy, 320, 240, 100, 5.0, &n) == -1 && n == 0, "stitch: no candidate -> no link");
    // settings: absent / 0 = off (StitchApply is never entered: key 0 is the 92984c1 code path), 1 = on
    const std::string base =
        "%YAML:1.0\n---\nPedestrians.Enabled: 1\nPedestrians.RootPxSigma: 1.5\nPedestrians.LogDepthSigma: 0.031\nPedestrians.SkeletonOverStature: 0.9027\n"
        "Pedestrians.StatureFixedM: 1.7\nPedestrians.Qv: 0.1386\nPedestrians.FootprintPxSigma: 2.0\nPedestrians.T1Sigma: 0.02\nPedestrians.T2Sigma: 0.1\n"
        "Pedestrians.CRoot: 0.55\nPedestrians.CLeg: 0.55\nPedestrians.MinTrackKeyframes: 3\nPedestrians.MinStanceBoxPx: 80\nPedestrians.MinFootObservations: 2\n"
        "Pedestrians.MinLpx: 0.0\nPedestrians.HuberScale: 1.0\nPedestrians.MaskHeightM: 1.773\nPedestrians.GateCenter: -0.0043\nPedestrians.GateSigma: 0.0417\n"
        "Pedestrians.GateK: 0.0\nPedestrians.MotionPrior: isotropic\nPedestrians.Dir: /x\nPedestrians.FloorContact: none\n";
    auto cfg = [&](const std::string &extra) {
        cv::FileStorage fs(base + extra, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        return PedestrianParams::Configure(fs);
    };
    auto throws = [&](const std::string &extra) {
        try { cfg(extra); } catch (const std::runtime_error &) { return true; }
        return false;
    };
    const std::string ok = "Pedestrians.InnovGate: 0\nPedestrians.TrackBias: 0\n";
    CHECK(cfg(ok) && !PedestrianParams::Get().trackStitch, "stitch settings: off when absent");
    CHECK(cfg(ok + "Pedestrians.TrackStitch: 0\n") && !PedestrianParams::Get().trackStitch, "stitch settings: 0 is off");
    CHECK(cfg(ok + "Pedestrians.TrackStitch: 1\n") && PedestrianParams::Get().trackStitch, "stitch settings: 1 is on");
    CHECK(throws("Pedestrians.InnovGate: 0\nPedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.1\nPedestrians.BiasMinContacts: 0\nPedestrians.TrackStitch: 1\n"), "stitch settings: TrackBias 1 throws");
    CHECK(cfg("Pedestrians.InnovGate: 0\nPedestrians.TrackBias: 1\nPedestrians.BiasSigma: 0.1\nPedestrians.BiasMinContacts: 0\nPedestrians.TrackStitch: 0\n"), "stitch settings: TrackBias 1 with stitching off is accepted");
    PedestrianParams::Get() = PedestrianParams();
}

// 1 Dec 13:45: the velocity prior only without recent history; a 20-state track at 1.3 m/s is not pulled toward 0
namespace
{
    class TestPosEdge : public g2o::BaseUnaryEdge<3, Eigen::Vector3d, VertexPedState>
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        bool read(std::istream &) override { return false; }
        bool write(std::ostream &) const override { return false; }
        void computeError() override { _error = static_cast<const VertexPedState *>(_vertices[0])->p() - _measurement; }
        void linearizeOplus() override
        {
            _jacobianOplusXi.setZero();
            _jacobianOplusXi.template block<3, 3>(0, 0).setIdentity();
        }
    };
    // returns the estimated x velocities; prior on the states for which `withPrior(i)` holds
    template <class F>
    std::vector<double> WalkTrack(int n, double speed, double dt, F withPrior, int &nPrior)
    {
        g2o::SparseOptimizer opt;
        g2o::BlockSolverX::LinearSolverType *ls = new g2o::LinearSolverDense<g2o::BlockSolverX::PoseMatrixType>();
        opt.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(new g2o::BlockSolverX(ls)));
        std::vector<VertexPedState *> v;
        nPrior = 0;
        for (int i = 0; i < n; ++i)
        {
            auto *s = new VertexPedState();
            s->setId(i);
            Vec6 x;
            x << speed * dt * i, 2.0, 0.0, 0.0, 0.0, 0.0; // velocity initialised at 0
            s->setEstimate(x);
            opt.addVertex(s);
            v.push_back(s);
            auto *m = new TestPosEdge();
            m->setVertex(0, s);
            m->setMeasurement(Eigen::Vector3d(speed * dt * i, 2.0, 0.0));
            m->setInformation(Eigen::Matrix3d::Identity() / (0.05 * 0.05));
            opt.addEdge(m);
            if (i > 0)
            {
                auto *w = new EdgePedWna();
                w->setVertex(0, v[i - 1]);
                w->setVertex(1, s);
                w->setMeasurement(Vec6::Zero());
                w->SetDt(dt, 0.1386);
                opt.addEdge(w);
            }
            if (withPrior(i))
            {
                ++nPrior;
                auto *e = new EdgePedVelPrior();
                e->setVertex(0, s);
                e->setInformation(Eigen::Vector3d(1 / (0.791 * 0.791), 1 / (0.791 * 0.791), 1 / (0.174 * 0.174)).asDiagonal());
                opt.addEdge(e);
            }
        }
        opt.initializeOptimization();
        opt.optimize(20);
        std::vector<double> vx;
        for (auto *s : v)
            vx.push_back(s->v()(0));
        return vx;
    }
} // namespace

static void VelPriorHistoryTests()
{
    CHECK(VelPriorNeeded(false, 0.0), "velocity prior 13:45: a state without a predecessor (single state, track start, oldest in the window) gets the prior");
    CHECK(!VelPriorNeeded(true, 0.2) && !VelPriorNeeded(true, 0.4), "velocity prior 13:45: a predecessor <= 0.4 s earlier -> no prior");
    CHECK(VelPriorNeeded(true, 0.41) && VelPriorNeeded(true, 3.0), "velocity prior 13:45: a gap > 0.4 s -> prior");
    const double dt = 0.2, speed = 1.3;
    int nP = 0, nAll = 0;
    const std::vector<double> vx = WalkTrack(20, speed, dt, [&](int i) { return VelPriorNeeded(i > 0, dt); }, nP);
    double worst = 0, mean = 0;
    for (size_t i = 0; i < vx.size(); ++i)
    {
        if (i > 0) // Marco 1 Dec: every state except the one carrying the prior
            worst = std::max(worst, std::abs(vx[i] - speed));
        mean += vx[i] / vx.size();
    }
    CHECK(nP == 1, "velocity prior 13:45: a 20-state track sampled every 0.2 s gets the prior on its first state only");
    std::ostringstream ss;
    ss << "velocity prior 13:45: 20-state track at 1.3 m/s, every state but the prior-carrying first within 0.05 m/s of its speed (worst |dv| " << worst << "; state 0 " << vx[0] << ")";
    CHECK(worst <= 0.05, ss.str());
    const std::vector<double> vxAll = WalkTrack(20, speed, dt, [](int) { return true; }, nAll);
    double meanAll = 0, worstAll = 0;
    for (size_t i = 0; i < vxAll.size(); ++i)
    {
        meanAll += vxAll[i] / vxAll.size();
        if (i > 0)
            worstAll = std::max(worstAll, std::abs(vxAll[i] - speed));
    }
    CHECK(worstAll > 0.05, "velocity prior 13:45: the replaced behaviour (prior on every state) fails the same check (it biases the track toward 0)");
    std::cout << "info: velocity prior 13:45: 20-state track at 1.3 m/s, mean estimated speed " << mean << " (prior on the first state only) vs " << meanAll
              << " (prior on every state, the replaced behaviour)" << std::endl;
    int n1 = 0;
    WalkTrack(1, speed, dt, [&](int i) { return VelPriorNeeded(i > 0, dt); }, n1);
    CHECK(n1 == 1, "velocity prior 13:45: a single state gets the prior");
}

int main()
{
    LevelTests<g2o::VertexSE3Expmap>("SE3");
    LevelTests<VertexPose>("VertexPose");
    FloorPxTests<g2o::VertexSE3Expmap>("SE3");
    FloorPxTests<VertexPose>("VertexPose");
    FloorPxGateTests();
    FloorPxSettingsTests();
    C4Tests();
    FloorTests<g2o::VertexSE3Expmap>("SE3");
    FloorTests<VertexPose>("VertexPose");
    RegionalFloorTests();
    FloorIoTests();
    // ------------------------------------------------------------------------------------------------ 1. Jacobians
    JacobianTests<g2o::VertexSE3Expmap>("SE3");
    JacobianTests<VertexPose>("VertexPose");
    {
        VertexPedState a, b;
        Vec6 xa, xb;
        xa << V3(2), V3(1);
        xb << V3(2), V3(1);
        a.setEstimate(xa);
        b.setEstimate(xb);
        EdgePedWna e;
        e.setVertex(0, &a);
        e.setVertex(1, &b);
        e.setMeasurement(Vec6::Zero());
        e.SetDt(0.37, 0.14);
        CheckEdge(&e, "white-noise-acceleration prior");
        // information is the inverse of Q = q kron([[dt^3/3, dt^2/2],[dt^2/2, dt]], I3)
        const double dt = 0.37, q = 0.14;
        Eigen::Matrix<double, 6, 6> Q;
        Q << dt * dt * dt / 3 * Eigen::Matrix3d::Identity(), dt * dt / 2 * Eigen::Matrix3d::Identity(),
            dt * dt / 2 * Eigen::Matrix3d::Identity(), dt * Eigen::Matrix3d::Identity();
        Q *= q;
        CHECK((e.information() * Q - Eigen::Matrix<double, 6, 6>::Identity()).cwiseAbs().maxCoeff() < 1e-10, "WNA information == Q^-1 (closed form)");
    }
    {
        VertexPedState s;
        Vec6 x;
        x << 3.0, 2.0, 1.1, 0.0, 0.0, 0.0;
        s.setEstimate(x);
        g2o::VertexSBAPointXYZ f;
        f.setEstimate(Eigen::Vector3d(2.6, 1.7, 0.2));
        EdgePedTie1 t1(0.55, 1.72);
        t1.setVertex(0, &s);
        t1.setVertex(1, &f);
        t1.setMeasurement(0.0);
        CheckEdge(&t1, "tie T1");
        EdgePedTie2 t2(0.55, 1.72); // horizontal offset 0.5 m < c_leg H0 = 0.946 m: inactive (hinge) -> exactly zero Jacobian
        t2.setVertex(0, &s);
        t2.setVertex(1, &f);
        t2.setMeasurement(0.0);
        CheckEdge(&t2, "tie T2, inactive branch");
        f.setEstimate(Eigen::Vector3d(1.5, 0.9, 0.2)); // horizontal offset 1.7 m: active
        CheckEdge(&t2, "tie T2, active branch");
        t2.computeError();
        CHECK(t2.error()(0) > 0.5, "tie T2 active: positive hinge error");
    }

    // ------------------------------------------------------------------------------------------------ 2. absorption
    // Camera block of the information matrix after eliminating everything else, with and without a person.
    //   cameras K=5 (SE3), landmarks M=40 observed by all cameras (EdgePedReproj<PointXYZ> as the static-feature factor),
    //   person: one state per camera, root reprojection + log range (camera-relative factors only; the stature is a constant).
    {
        const int K = 5, M = 40;
        const double fx = 415.7, cx = 360.0, cy = 240.0;
        std::vector<g2o::VertexSE3Expmap *> cams;
        for (int k = 0; k < K; ++k)
            cams.push_back(MakeSE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()));
        for (int k = 0; k < K; ++k)
        {
            Eigen::Matrix3d R = Eigen::AngleAxisd(0.05 * k, Eigen::Vector3d::UnitY()).toRotationMatrix();
            cams[k]->setEstimate(g2o::SE3Quat(R, Eigen::Vector3d(-0.3 * k, 0.02 * k, 0.0)));
        }
        std::vector<g2o::VertexSBAPointXYZ *> pts;
        for (int m = 0; m < M; ++m)
        {
            auto *p = new g2o::VertexSBAPointXYZ();
            p->setEstimate(Eigen::Vector3d(U(-3, 3), U(-2, 2), U(4, 12)));
            pts.push_back(p);
        }
        std::vector<VertexPedState *> ps;
        for (int k = 0; k < K; ++k)
        {
            auto *s = new VertexPedState();
            Vec6 x;
            x << Eigen::Vector3d(1.0 + 0.1 * k, 0.2, 6.0), Eigen::Vector3d::Zero();
            s->setEstimate(x);
            ps.push_back(s);
        }
        // dense assembly: variable offsets
        const int nC = 6 * K, nP = 3 * M, nS = 6 * K, N = nC + nP + nS;
        auto offC = [&](int k) { return 6 * k; };
        auto offP = [&](int m) { return nC + 3 * m; };
        auto offS = [&](int k) { return nC + nP + 6 * k; };
        auto addEdge = [&](Eigen::MatrixXd &Hm, g2o::OptimizableGraph::Edge *e, const std::vector<int> &offs) {
            e->computeError();
            const int m = e->dimension();
            Eigen::MatrixXd Om = Eigen::Map<const Eigen::MatrixXd>(e->informationData(), m, m);
            std::vector<Eigen::MatrixXd> J;
            for (size_t i = 0; i < offs.size(); ++i)
                J.push_back(Analytic(e, static_cast<int>(i)));
            for (size_t i = 0; i < offs.size(); ++i)
                for (size_t j = 0; j < offs.size(); ++j)
                    Hm.block(offs[i], offs[j], J[i].cols(), J[j].cols()) += J[i].transpose() * Om * J[j];
        };
        Eigen::MatrixXd H0 = Eigen::MatrixXd::Zero(N, N), H1 = Eigen::MatrixXd::Zero(N, N);
        for (int k = 0; k < K; ++k)
            for (int m = 0; m < M; ++m)
            {
                EdgePedReproj<g2o::VertexSBAPointXYZ, g2o::VertexSE3Expmap> e(fx, fx, cx, cy);
                e.setVertex(0, pts[m]);
                e.setVertex(1, cams[k]);
                const Eigen::Vector3d Xc = cams[k]->estimate().map(pts[m]->estimate());
                e.setMeasurement(Eigen::Vector2d(fx * Xc(0) / Xc(2) + cx, fx * Xc(1) / Xc(2) + cy));
                e.setInformation(Eigen::Matrix2d::Identity() / (1.5 * 1.5));
                addEdge(H0, &e, {offP(m), offC(k)});
                addEdge(H1, &e, {offP(m), offC(k)});
            }
        // gauge: fix camera 0 (drop its rows/columns below by eliminating nothing from it; the comparison is on the full camera block)
        Eigen::MatrixXd Hc = H1;
        for (int k = 0; k < K; ++k)
        {
            EdgePedReproj<VertexPedState, g2o::VertexSE3Expmap> er(fx, fx, cx, cy);
            er.setVertex(0, ps[k]);
            er.setVertex(1, cams[k]);
            const Eigen::Vector3d Xc = cams[k]->estimate().map(ps[k]->p());
            er.setMeasurement(Eigen::Vector2d(fx * Xc(0) / Xc(2) + cx + 0.4, fx * Xc(1) / Xc(2) + cy - 0.3)); // non-zero residual
            er.setInformation(Eigen::Matrix2d::Identity() / (1.5 * 1.5));
            addEdge(H1, &er, {offS(k), offC(k)});
            EdgePedLogRange<g2o::VertexSE3Expmap> el;
            el.setVertex(0, ps[k]);
            el.setVertex(1, cams[k]);
            el.setMeasurement(std::log(Xc.norm()) + 0.02);
            el.setInformation(Eigen::Matrix<double, 1, 1>::Identity() / (0.031 * 0.031));
            addEdge(H1, &el, {offS(k), offC(k)});
        }

        auto cameraBlock = [&](const Eigen::MatrixXd &Hm, bool withPerson) {
            const int nKeep = nC;
            const int nElim = N - nC;
            Eigen::MatrixXd Hee = Hm.bottomRightCorner(nElim, nElim);
            const Eigen::MatrixXd Hce = Hm.topRightCorner(nKeep, nElim);
            // tiny ridge on the person variables only (their velocity components have no factor at all)
            for (int i = nP; i < nElim; ++i)
                Hee(i, i) += withPerson ? 1e-12 : 0.0;
            if (!withPerson)
            {
                // landmark-only reference: eliminate only the landmark block
                Eigen::MatrixXd Hpp = Hm.block(nC, nC, nP, nP);
                return Eigen::MatrixXd(Hm.topLeftCorner(nKeep, nKeep) - Hm.block(0, nC, nKeep, nP) * Hpp.ldlt().solve(Hm.block(nC, 0, nP, nKeep)));
            }
            return Eigen::MatrixXd(Hm.topLeftCorner(nKeep, nKeep) - Hce * Hee.ldlt().solve(Hce.transpose()));
        };
        const Eigen::MatrixXd I0 = cameraBlock(H0, false), I1 = cameraBlock(H1, true);
        const double rel = (I1 - I0).cwiseAbs().maxCoeff() / I0.cwiseAbs().maxCoeff();
        std::ostringstream ss;
        ss << "absorption: camera information block changes by " << rel << " (relative max-norm) when a camera-relative-only person is added";
        CHECK(rel < 1e-9, ss.str());

        // positive control: add the motion prior between consecutive states; the camera block must now change
        Eigen::MatrixXd H2 = H1;
        for (int k = 0; k + 1 < K; ++k)
        {
            EdgePedWna w;
            w.setVertex(0, ps[k]);
            w.setVertex(1, ps[k + 1]);
            w.setMeasurement(Vec6::Zero());
            w.SetDt(0.5, 0.14);
            addEdge(H2, &w, {offS(k), offS(k + 1)});
        }
        const Eigen::MatrixXd I2 = cameraBlock(H2, true);
        const double rel2 = (I2 - I0).cwiseAbs().maxCoeff() / I0.cwiseAbs().maxCoeff();
        std::ostringstream s2;
        s2 << "positive control: with the motion prior the camera block changes by " << rel2 << " (must be > 1e-6)";
        CHECK(rel2 > 1e-6, s2.str());
    }

    // ------------------------------------------------------------------------------------------------ 3. flag off
    {
        PedestrianParams::Get() = PedestrianParams(); // Enabled = false
        g2o::SparseOptimizer opt;
        bool threw = false;
        try { PedestrianBA::Add(opt, {}, nullptr, true, true, 0); } catch (const std::runtime_error &) { threw = true; }
        CHECK(threw, "flag off: PedestrianBA::Add refuses to run");
        threw = false;
        try { PedestrianFrameReader r("/nonexistent"); } catch (const std::runtime_error &) { threw = true; }
        CHECK(threw, "flag off: PedestrianFrameReader cannot be constructed (no pedestrian file can be opened)");
        long v, e;
        PedestrianBA::Counters(v, e);
        CHECK(v == 0 && e == 0, "flag off: no person vertex or edge was ever created");
        cv::FileStorage fs("%YAML:1.0\n---\nPedestrians.Enabled: 0\n", cv::FileStorage::READ | cv::FileStorage::MEMORY);
        CHECK(!PedestrianParams::Configure(fs), "flag off: Configure() with Pedestrians.Enabled: 0 reads no other key");
        cv::FileStorage fs2("%YAML:1.0\n---\nPedestrians.Enabled: 1\n", cv::FileStorage::READ | cv::FileStorage::MEMORY);
        threw = false;
        try { PedestrianParams::Configure(fs2); } catch (const std::runtime_error &) { threw = true; }
        CHECK(threw, "flag on with a missing key: Configure() throws (no defaults)");
        PedestrianParams::Get() = PedestrianParams();
    }

    // 29 Nov anchor v2 gates (last, so the random draws of the earlier tests are unchanged)
    AnchorV2Tests<g2o::VertexSE3Expmap>("SE3");
    AnchorV2Tests<VertexPose>("VertexPose");
    // 1 Dec integrated build (last, so the earlier random draws are unchanged)
    Final2Tests<g2o::VertexSE3Expmap>("SE3");
    Final2Tests<VertexPose>("VertexPose");
    Final2OtherTests();
    VelPriorHistoryTests();
    StitchTests(); // 1 Dec 13:55 (last: no random draws)
    std::cout << (failures ? "FAILED" : "ALL PASSED") << " (" << failures << " failures)" << std::endl;
    return failures ? 1 : 0;
}
