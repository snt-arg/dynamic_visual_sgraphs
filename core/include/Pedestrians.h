// P9-C: pedestrian measurements and states for ORB-SLAM3's local BA.
//
// Everything here is inert unless `Pedestrians.Enabled: 1` is in the settings file (PedestrianParams::Enabled()).
// With the flag off no pedestrian input is read, no vertex or edge is created (core/src/PedestrianBA.cc is never entered).
#ifndef PEDESTRIANS_H
#define PEDESTRIANS_H

#include <array>
#include <cmath>
#include <cstdio>
#include <istream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/core.hpp>

namespace ORB_SLAM3
{

    // One pedestrian measured in one image (file schema: eval/phase9/P9-C/perception/PERCEPTION_SCHEMA.md).
    struct PedObs
    {
        int trackId = -1;           // tracker id (dynamic_keypoint_tracker)
        double rootU = 0, rootV = 0; // mask root (cu, vb - 0.55 h) [px]
        double lpx = 0;             // |nose - mean(heels)| in the image [px] (P1-B l_px); <= 0 -> no range measurement
        double maskH = 0;           // mask pixel height [px]; only used to initialise a state's depth when lpx <= 0
        // P9-C3: lowest foot keypoint (heel or toe, RTMW, score >= 0.3) of this person in this image [px]; `F` row of the per-frame file
        bool hasFoot = false;
        double footU = 0, footV = 0, footScore = 0;
    };

    // Stance claim of one track at one image, delivered LATE: the P4-S1 agree+timing claim at image t is final only 6 images later
    // (stance_foot_poc stance/fusion.py:72 TIMING_WINDOW_FRAMES = 6, :92 window, :110 near_in_time looks 6 images ahead).
    struct PedClaim
    {
        int trackId = -1;
        std::array<bool, 2> claim = {false, false};         // left, right foot
        std::array<double, 2> toeU = {0, 0}, toeV = {0, 0}; // toe-midpoint pixel of that foot at the claimed image
        double boxH = 0;                                     // person box height [px] (visibility gate for stance, P4-S1)
    };

    struct PedLateClaims
    {
        double stamp = 0;               // the CLAIMED image (the claims were finalised 6 images after it)
        std::vector<PedClaim> claims;
    };

    struct PedFrame
    {
        double stamp = 0;
        std::vector<PedObs> obs;    // sorted by trackId (the loader enforces it)
        std::vector<PedLateClaims> lateClaims; // claims finalised at this image, for earlier images (System::SetPedestrianFrame applies them)
    };

    // Settings (all required when Pedestrians.Enabled; no defaults). Sources are listed in eval/phase9/P9-C/factors.md.
    struct PedestrianParams
    {
        bool enabled = false;
        double rootPxSigma = 0;      // root keypoint reprojection [px]
        double logDepthSigma = 0;    // nose->heel log-depth factor
        double statureFixedM = 0;    // fixed stature H0 [m] (1.70: the convention of cL = L_skel / 1.70); not a state (P9-C2 5d)
        double skelOverStature = 0;  // L_skel / 1.70: nose->heel-mid length as a fraction of the fixed stature (P1-B_report.md:96-100)
        double qv = 0;               // white-noise-acceleration PSD [m^2/s^3]
        double footPxSigma = 0;      // stance footprint reprojection [px]
        double t1Sigma = 0, t2Sigma = 0; // root-over-footprint ties [m]
        double cRoot = 0, cLeg = 0;  // root height / leg length as fractions of stature
        int minTrackKeyframes = 0;   // measurements of a track seen in fewer graph keyframes are skipped
        double minStanceBoxPx = 0;   // stance only when the person box is at least this tall (P4-S1 visibility gate)
        int minFootObservations = 0; // a footprint vertex needs this many observations
        double minLpx = 0;           // observations with a nose->heel length below this [px] are not used (0: any valid length); tuning gate
        // range-consistency gate (P9-C2 5b.2): the nose->heel range and the mask-height range are independent cues; an observation whose log
        // difference d = log r_lpx - log r_mask is further than gateK * gateSigma from gateCenter loses its range factor (root reprojection stays).
        double maskHeightM = 0, gateCenter = 0, gateSigma = 0, gateK = 0; // gateK <= 0: gate off
        // P9-C3 floor contact (Pedestrians.FloorContact: none | regional | joint). All keys below are read only when the mode is not `none`.
        // P9-C3c: `shadow` = the A'/B' geometry and gates are evaluated and logged (ped_floor_px.log), no vertex / edge is added (calibration of the gates);
        // `regional_px` = A' + b, `joint_px` = B' + b: midpoint-of-feet contact, image-space residual pi(p_x, p_y, z_f + delta_v) - contact pixel.
        // P9-C5: `levels` = floor levels as landmark states (F1 contact + F2 points on the level [+ F3 platform height]) with b; `levels_shadow` = the levels are estimated from the
        // contacts of the current states and logged, no vertex / edge is added (level check, calibration).
        enum class FloorMode { None, Regional, Joint, Shadow, RegionalPx, JointPx, Levels, LevelsShadow };
        FloorMode floorMode = FloorMode::None;
        double floorSigmaRadialM = 0, floorSigmaTangentialM = 0; // metric residual (G - root)_xy along / across the horizontal viewing direction (c3_check0c calibration)
        double floorRegionRadiusM = 0;  // Variant A: radius R of the region whose static map points give z_f
        double floorContactOffsetM = 0; // delta: height of the lowest foot keypoint above the floor (calibrated, c3_check0c); added to the floor plane height
        double floorLowModeFraction = 0;  // Variant A estimator: 1 = highest histogram mode; < 1 = lowest local maximum with at least this fraction of the highest count
        int floorMinPoints = 0;         // Variant A: fewer map points below the camera in the region -> no z_f, no factor
        double floorBinM = 0;           // Variant A: height-histogram bin
        double floorBelowCameraM = 0;   // Variant A: only points lower than the camera by at least this margin
        int floorNeighbours = 0;        // Variant B: k static points that define the local plane
        double floorNeighbourRadiusM = 0; // Variant B: horizontal search radius around the ray/z_f intersection
        double floorBandM = 0;          // Variant B: neighbours must lie within +- this of the regional z_f (selection only; z_f is not a constraint in B)
        // P9-C3c (modes shadow / regional_px / joint_px)
        double floorMidDeltaM = 0;       // delta_v: height of the midpoint contact above the floor [m] (0.053, Marco 21 Oct)
        double floorSigmaPxU = 0, floorSigmaPxV = 0; // contact pixel noise [px] (horizontal 6.0, vertical 3.0; 5b rule)
        double floorZfBiasM = 0;         // median error of the regional z_f against the GT floor, subtracted from z_f (calibrated on the C4 base runs)
        double floorRaisedMaxM = 0;      // a contact whose regional z_f is more than this above the map's global lowest floor mode is dropped (raised surface)
        double floorMinElevDeg = 0;      // a contact whose foot ray is less than this below the horizontal is dropped (calibrated)
        double floorPlaneSigmaMaxM = 0;  // B': the qualifying static points must have a height scatter below this
        double floorPlausM = 0;         // plausibility: contact height within +- this of the local floor estimate (log + check script)
        // P9-C5 (read only when FloorContact is levels | levels_shadow; calibrated on tuning data, constants_c5.md; the design constants are in PedestrianLevels.h)
        double levelSigmaA = 0, levelSigmaPt = 0, levelSMax = 0;
        // P9-L Part 4 step 1b: poster / static-person rejection (GT-free). A track whose estimated world-root extent stays <= posterMaxExtentM over >= posterMinDurationS while the camera subtends >=
        // posterMinParallaxDeg at its range is a poster: it creates no pedestrian factors and the runner leaves its instance mask out of the ORB mask. Pedestrians.PosterReject: 0 | 1 (default 0 = off).
        bool posterReject = false;
        double posterMinDurationS = 0, posterMinParallaxDeg = 0, posterMaxExtentM = 0;
        double footGateTau = 0;      // P9-L: foot-validity gate, a contact whose foot pixel is more than tau * maskH above the mask bottom is rejected; 0 = off
        bool platformHeight = false;                   // Pedestrians.PlatformHeight: off | on (F3)
        double platformHeightM = 0, platformSigmaM = 0; // h_cam, sigma_h (read only when on)
        // P9-C3b per-track log-scale bias b_j: prior N(0, biasSigma^2); biasMinContacts > 0: b_j exists only for tracks with
        // at least that many foot observations on free states in the BA window (otherwise b = 0 for that call); 0: always.
        // P9-M: Pedestrians.TrackBias (0 | 1, required in every floor mode) switches b_j; BiasSigma / BiasMinContacts are read only when it is 1.
        bool trackBias = false;
        double biasSigma = 0;
        int biasMinContacts = 0;
        // P9-C4 motion prior (Pedestrians.MotionPrior: isotropic | anisotropic). isotropic: Q = qv (x) [[dt^3/3, dt^2/2],[dt^2/2, dt]] on all three axes (P9-C..C3);
        // anisotropic: Q = diag(qvH, qvH, qvZ) (x) [[...]] in the gravity-aligned world frame (metric maps only; the prior is only ever added there).
        enum class MotionPrior { Isotropic, Anisotropic };
        MotionPrior motionPrior = MotionPrior::Isotropic;
        double qvH = 0, qvZ = 0;     // read only when anisotropic
        // P9-C4 prediction-based innovation gate (Pedestrians.InnovGate: 0 | 1; metric maps only). All keys below are read only when the gate is on.
        bool innovGate = false;
        bool innovShadow = false;                      // Pedestrians.InnovGate: 2 = log-only: tests are computed and logged at decision time, every measurement is accepted
        double innovScale[4] = {1, 1, 1, 1};           // P9-C4 II: covariance scale s_k by chain age k of the tested measurement (k = 3, 4, 5, >= 6): reject iff d^2 > s_k chi2(0.99, dof)
        double innovChi2Dof2 = 0, innovChi2Dof3 = 0;   // rejection thresholds chi2(0.99, 2) and chi2(0.99, 3)
        int innovFreeKeyframes = 0;                    // the first this-many accepted measurements of a track are not gated
        int innovReinitRejections = 0;                 // this many consecutive rejections re-initialise the track
        double innovP0PosXY = 0, innovP0PosZ = 0, innovP0VelXY = 0, innovP0VelZ = 0; // state standard deviations of P0 = diag(...)^2 (world frame; m, m/s)
        // R16 (prototype): Pedestrians.ScaleAnchor 0 | 1 (optional, default 0 = no new code path). 1: one log-depth edge per qualifying pedestrian observation between the keyframe pose
        // and the static map point next to the foot (PedestrianBA.cc, EdgePedScaleAnchor). ScaleAnchorSigma: optional, read only when on (default 0.20; the declared sigma sweep).
        bool scaleAnchor = false;
        double scaleAnchorSigma = 0.20;
        // 29 Nov (anchor v2): Pedestrians.ScaleAnchorFloorV2 0 | 1 (optional, read only when ScaleAnchor is on; default 0 = the R16 floor point and level-camera row transfer).
        // 1: the floor point is re-chosen in every call among this BA's map-point vertices (nearest the foot ray, below the camera, within 0.05 x range of the ray), a per-call floor
        // consistency test (|h - median h| <= 0.1 x camera height above it; < 3 candidates: no anchor edge in the call) and the exact ray / horizontal-plane depth transfer
        // (PedestrianFactors.h: AnchorV2Select, EdgePedScaleAnchorV2).
        bool scaleAnchorFloorV2 = false;
        // 30 Nov (anchor v2.1): Pedestrians.ScaleAnchorGate g (optional, read only when ScaleAnchor is on; default 0 = off = v2 exactly; > 0 requires ScaleAnchorFloorV2 1).
        // g > 0: an accepted observation whose residual |e| = |log z_map - log z_metric| from the current estimates before the solve exceeds g adds no edge in that call
        // (counted in n_no_vertex and n_gated of the anchor log, written to the per-edge log with kind <kind>_gated; PedestrianFactors.h AnchorGatePass).
        double scaleAnchorGate = 0;
        // 30 Nov 13:00 (scale-observer feasibility): Pedestrians.ScaleAnchorLogOnly 0 | 1 (optional, default 0). 1 requires ScaleAnchor 0: the v2.1 anchor path runs in every BA
        // call (floor selection, z_map, e, gate decision; gate = ScaleAnchorGate, 0.5 when absent) and is logged to the per-edge log, but no edge is added.
        bool scaleAnchorLogOnly = false;
        // 1 Dec (p9-final2-cand): Pedestrians.ScaleAnchorV22 0 | 1 (optional, default 0): near-person candidate (0.5 m of the foot ray, +-30 % of the stature distance x map scale),
        // anchor edge unary on the keyframe pose with the point fixed, edges only on free keyframes. Requires ScaleAnchor 1, ScaleAnchorFloorV2 1, ScaleAnchorGate 0.
        bool scaleAnchorV22 = false;
        // 1 Dec: Pedestrians.VelocityPrior 0 | 1 (optional, default 0): zero-mean Gaussian on the world velocity of a free state without recent history in the BA (13:45
        // amendment, PedestrianFactors.h VelPriorNeeded: no same-track predecessor in the BA, a re-initialised track, or the predecessor > 0.4 s earlier), metric graphs, sigma (h, h, z) =
        // Pedestrians.VelocityPriorSigmaH / VelocityPriorSigmaZ (m/s, required when on). One class (moving): no static class (velocity-prior Step 2, laptop a3065a3).
        bool velocityPrior = false;
        double velPriorSigmaH = 0, velPriorSigmaZ = 0;
        double huberScale = 0;       // multiplies every Huber threshold of the pedestrian measurement factors (1 = the chi2-95 % values of Optimizer.cc:1994-1995)
        std::string dir;             // per-frame input directory (read by the runner, not by the library)
        // 4 Dec stature oracles (diagnostic only, never a method): Pedestrians.OracleStatureDir (optional string; absent or empty = off). When set, the file
        // <OracleStatureDir>/<last component of Pedestrians.Dir>.txt holds `track H` rows (H in metres, one row per track id); an observation of a listed track uses
        // that H wherever the fixed stature enters a measurement (mask gate, innovation gate, initial depth, log-range, every anchor variant and its logged z_metric);
        // other tracks keep StatureFixedM. Stance ties (EdgePedTie1/2, the c_root ground point) keep StatureFixedM, as in p9-oracle a64b866.
        bool statureTableOn = false;
        std::map<int, double> statureByTrack;
        double ObsStature(int trackId) const
        {
            if (statureTableOn)
            {
                const auto it = statureByTrack.find(trackId);
                if (it != statureByTrack.end())
                    return it->second;
            }
            return statureFixedM;
        }

        static PedestrianParams &Get();
        static bool Enabled() { return Get().enabled; }
        // Reads the Pedestrians.* keys; throws std::runtime_error naming the first missing key. Returns enabled.
        static bool Configure(cv::FileStorage &fs);
    };

    // 4 Dec stature oracle table: `track H` rows, '#' comments and blank lines allowed; every H finite and > 0 (no plausibility bound: the oracle tables are used as given,
    // e.g. Part A kept 21.2 m and 29.5 m recovered statures under its rule), every track id once.
    // Returns false and sets err on a malformed table (the caller throws).
    inline bool ParseStatureTable(std::istream &in, std::map<int, double> &out, std::string &err)
    {
        out.clear();
        std::string line;
        int n = 0;
        while (std::getline(in, line))
        {
            ++n;
            const size_t a = line.find_first_not_of(" \t\r");
            if (a == std::string::npos || line[a] == '#')
                continue;
            int tid = 0;
            double h = 0;
            char extra = 0;
            if (std::sscanf(line.c_str(), " %d %lf %c", &tid, &h, &extra) != 2 || !std::isfinite(h) || !(h > 0))
            {
                err = "line " + std::to_string(n) + ": '" + line + "' (expected `track H` with H > 0)";
                return false;
            }
            if (!out.emplace(tid, h).second)
            {
                err = "line " + std::to_string(n) + ": track " + std::to_string(tid) + " listed twice";
                return false;
            }
        }
        return true;
    }

    // P9-C4 innovation gate: the decision taken once, when a (keyframe, track) measurement first reaches a metric BA call. Persisted on the keyframe so a
    // later window does not re-decide it (the track's last written-back state moves with every solve).
    struct PedGateRec
    {
        enum Status { ACCEPTED = 1, REJECTED = 2, REINIT = 3 };
        int status = ACCEPTED;
        int chainIdx = 0;     // accepted measurements in the track's current chain after this decision (a REINIT starts the chain at 1)
        int consecRej = 0;    // consecutive rejections after this decision
        bool tested = false;  // false: accepted without a test (free keyframes, or no written-back predecessor in the window)
        int dof = 0;
        double d2 = 0;        // Mahalanobis distance^2 of the innovation (tested only)
        double dt = 0;        // time to the predecessor state
        double predStamp = 0; // stamp of the keyframe whose written-back state was propagated
    };

    // Persistent per-keyframe state of one track (world frame; the map is metric once the IMU is initialised).
    struct PedState
    {
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        Eigen::Vector3d v = Eigen::Vector3d::Zero();
    };

    // Reads the per-frame files written by eval/phase9/P9-C/perception/p9c_assemble.py. Used by the runner only,
    // and only constructed when the flag is on.
    class PedestrianFrameReader
    {
    public:
        explicit PedestrianFrameReader(const std::string &dir); // <dir>/<stamp_ns:019d>.ped.txt
        // Returns the frame whose stamp equals `stamp` to 1 ms; throws if the file is missing (every image has one, possibly empty).
        std::shared_ptr<PedFrame> Read(double stamp) const;
        std::size_t FilesOpened() const { return mnOpened; }

    private:
        std::string mDir;
        mutable std::size_t mnOpened = 0;
    };

} // namespace ORB_SLAM3

#endif
