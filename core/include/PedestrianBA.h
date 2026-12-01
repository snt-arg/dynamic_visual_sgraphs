// P9-C: the one helper that adds pedestrian vertices and edges to a local BA graph. Called from
// Optimizer::LocalBundleAdjustment (poses = g2o::VertexSE3Expmap) and Optimizer::LocalInertialBA (poses = VertexPose).
#ifndef PEDESTRIAN_BA_H
#define PEDESTRIAN_BA_H

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "KeyFrame.h"
#include "Map.h"
#include "PedestrianFactors.h"
#include "Pedestrians.h"
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"

namespace ORB_SLAM3
{
    struct PedGraphKF
    {
        KeyFrame *kf;
        bool fixed; // pose vertex is fixed in the graph; its person states are then fixed too (as ORB-SLAM3 fixes keyframes)
    };

    struct PedGraph
    {
        struct StateHandle
        {
            int track;
            KeyFrame *kf;
            ped::VertexPedState *v;
            bool fixed;
        };
        std::vector<StateHandle> states;                       // deterministic order: track id, then keyframe time
        unsigned long levelEpoch = 0;                          // P9-L: epoch of the map's level set when Add read it (WriteBack skips the level update if it changed)
        enum Type { ROOT = 0, RANGE, WNA, FOOT, T1, T2, FLOOR, BIAS, LVPT, PLAT, NTYPES }; // LVPT = F2 point on level, PLAT = F3 platform height (P9-C5)
        struct FloorHandle // one floor-contact edge (P9-C3): written back with the state it belongs to
        {
            int track;
            KeyFrame *kf;
            g2o::OptimizableGraph::Edge *e;                            // ped::EdgePedFloorContact<VertexPose> if `imu`, else <g2o::VertexSE3Expmap>
            bool imu;
            double zRegional;                                          // the regional z_f at build time (Variant A: the plane height; B: selection reference)
        };
        std::vector<FloorHandle> floors;
        struct PxHandle // one midpoint floor-contact edge (P9-C3c): the residual at the solution is written to the px log
        {
            unsigned long kf;
            int track;
            g2o::OptimizableGraph::Edge *e;
        };
        std::vector<PxHandle> pxFloors;
        int nPxNoZf = 0, nPxRaised = 0, nPxElev = 0, nPxNoNeighbours = 0, nPxPlane = 0;
        struct BiasHandle
        {
            int track;
            ped::VertexPedBias *v;
        };
        struct LevelHandle // P9-C5: a level vertex of this call, written back to the map's LevelSet
        {
            int id;
            ped::VertexFloorLevel *v;
        };
        std::vector<LevelHandle> levels;
        std::vector<BiasHandle> biases; // P9-C3b: one per track with a bias vertex (written back to Map::SetPedBias)
        int nFloor = 0, nFloorNoObs = 0, nFloorNoZf = 0, nFloorNoNeighbours = 0, nFloorGrazing = 0;
        // R16 scale anchor (prototype): its edges are kept apart from `edges` / `byType` (the counters file and the edge totals of the other factors are unchanged)
        std::vector<g2o::OptimizableGraph::Edge *> anchors;
        // 28 Nov (17:10 order, logging only): per-edge record of each anchor edge, aligned with `anchors`; filled only when P9_ANCHOR_EDGE_LOG names a file
        struct AnchorEdgeRec
        {
            unsigned long kf = 0, mp = 0;
            int track = -1, nSel = 0;
            double stamp = 0, zMetric = 0, zMapPre = 0, ratio = 0, e0 = 0;
            double footU = 0, footV = 0, footScore = 0, lpx = 0, maskH = 0, rootU = 0, rootV = 0;
            bool pass = false; // 30 Nov 13:00 log-only: |e| <= gate (A2.1 would add the edge)
            bool kfFixed = false, fixedKf = false; // 1 Dec: PedGraphKF::fixed of the keyframe; fixedKf = a v2.2 observation on a fixed keyframe (no edge)
            double pc[3] = {0, 0, 0}, pw[3] = {0, 0, 0}, cw[3] = {0, 0, 0}; // map point in the camera / world frame, camera centre in the world frame (before the solve)
        };
        std::vector<AnchorEdgeRec> anchorRecs;
        std::vector<AnchorEdgeRec> anchorGatedRecs;            // 30 Nov v2.1: observations rejected by Pedestrians.ScaleAnchorGate (per-edge log only)
        int nAnchorAccFree = 0, nAnchorAccFixed = 0;               // 1 Dec v2.2: accepted observations on free / on fixed keyframes (edges only on free ones)
        std::vector<g2o::OptimizableGraph::Edge *> velPriors;      // 1 Dec: velocity-prior edges (kept apart from byType, as the anchors)
        int nVpStates = 0, nVpFreeStates = 0;                      // 1 Dec 13:45: free states that got the velocity prior / free states considered (prior on, metric)
        int nAnchorGated = 0;                                  // 30 Nov v2.1: of nAnchorNoVertex, rejected by the residual gate
        int nAnchorObs = 0, nAnchorNoVertex = 0;               // qualifying observations (T4 rule) in the window; of them, without an edge because the chosen point has no vertex in this BA
        bool anchorLogged = false;                             // a log row is pending for this call (P9_ANCHOR_LOG set)
        double anchorT0 = 0, anchorPre[4] = {0, 0, 0, 0};      // steady-clock time at Add; median, q25, q75 of e and share with |e| > 1.345 sigma before the solve
        std::vector<g2o::OptimizableGraph::Edge *> edges;      // every edge added (for tests / logging)
        std::vector<g2o::OptimizableGraph::Edge *> byType[NTYPES];
        // counters (also printed once per call when non-zero)
        int nTracks = 0, nSkippedTracks = 0, nRoot = 0, nRange = 0, nWna = 0, nFoot = 0, nFootVertices = 0, nTie = 0, nDroppedDepth = 0;
    };

    class PedestrianBA
    {
    public:
        // `kfs` is the full graph: free and fixed keyframes whose pose vertices already exist in `opt` with id = KeyFrame::mnId.
        // `metric` = the map is metric and gravity-aligned (IMU initialised): range, motion and stance factors are added;
        // otherwise only the scale-free root reprojection is (pre-IMU-init maps have arbitrary scale; Marco, 20 Oct).
        // `mpVertexBase`: the map-point vertex of MapPoint mp has id mp->mnId + mpVertexBase in `opt` (LocalInertialBA: maxKFid * 5 + 1); only used by
        // Pedestrians.FloorContact: joint (Variant B), which also un-marginalises the chosen point vertices (a plane factor couples k landmarks).
        static PedGraph Add(g2o::SparseOptimizer &opt, const std::vector<PedGraphKF> &kfs, Map *pMap, bool metric, bool inertialPoses,
                            unsigned long mpVertexBase);

        // P9-C5: per-contact level log (modes levels | levels_shadow), text, hexfloat. One row per (keyframe, track), the last write:
        //   map_id kf_id stamp track hc level_id level_z transitional n_levels in_call
        // then `L` rows, the last state of every level seen: L map_id level_id z n_contacts n_f2_points_max n_merges_map
        static void DumpLevelsLog(const std::string &path);

        // P9-H A2: append a deterministic event record. Sensor time and frame index
        // are required for every event, including runner-owned IMU/reset/scale events.
        static void RecordEvent(const std::string &type, double sensorTimestamp, unsigned long frameIndex,
                                unsigned long mapId, unsigned long epoch, int id = -1, int otherId = -1,
                                double height = 0, double otherHeight = 0, int contacts = 0, int otherContacts = 0,
                                double scale = 0, const std::string &tag = std::string());
        // P9-H A4.4 / A5: a carried level keeps its creation record: the (map, new epoch, id) entry copies the (map, old epoch, id) one, and its founding contacts are not logged again.
        static void CarryLevelRecord(unsigned long mapId, unsigned long oldEpoch, unsigned long newEpoch, int id);

        // P9-L Part 4 step 1b: poster rejection (Pedestrians.PosterReject). IsPosterTrack: the track has been flagged (latched); the runner leaves the instance mask of a flagged track out of the ORB mask.
        // DumpPosterLog: skipped (keyframe, track) entries and the flagged tracks with the flag time and the features that triggered it.
        static bool IsPosterTrack(int trackId);
        static void DumpPosterLog(const std::string &path);

        // Variant A: robust mode of the heights of the points `pts` (map frame, z up) inside the horizontal radius R of `centre` and lower than the
        // camera height `zCamera` by at least `belowCamera`: 3-bin-smoothed histogram (bin width `bin`), highest count (lowest bin on ties), median of
        // the points of the winning 3 bins. `lowModeFraction` q < 1: the winning window is instead the LOWEST local maximum of the smoothed histogram whose
        // count is >= q * (highest count) -- floors are the lowest large horizontal surface, table tops and beds are higher. q = 1: the highest count.
        // ok = false when fewer than `minPoints` points are in the region.
        struct FloorEstimate
        {
            bool ok = false;
            double zf = 0;
            int nRegion = 0, nMode = 0;
        };
        static FloorEstimate RegionalFloor(const std::vector<Eigen::Vector3d> &pts, const Eigen::Vector2d &centre, double zCamera, double R, double bin,
                                           double belowCamera, int minPoints, double lowModeFraction);

        // Last written floor-contact record of every (keyframe, track): text, hexfloat. Columns: kf_id stamp track zp(plane height) z_regional Gx Gy Gz
        // px py pz s nPts  (G = foot-ray / plane intersection, p = optimised root, s = ray depth).
        static void DumpFloorLog(const std::string &path);

        // P9-C3c: every midpoint contact the geometry and gates looked at (modes shadow / regional_px / joint_px), one row per (keyframe, track), text:
        //   kf_id stamp track stage zf_raw zf_glob elev_deg u v nRegion nQual sigQual res_u res_v
        // stage 0 = passed every gate (an edge exists unless the mode is `shadow`), 1 = no regional z_f, 2 = raised surface (zf_raw - zf_glob > FloorRaisedMaxM),
        // 3 = foot ray less than FloorMinElevDeg below the horizontal, 4 = fewer than k qualifying static points, 5 = plane scatter >= FloorPlaneSigmaMaxM
        // (stages 4, 5 only evaluated when the mode is joint_px or shadow); res_* = contact-pixel residual of the edge at the solution (0 if no edge).
        static void DumpFloorPxLog(const std::string &path);

        // P9-C4: every innovation-gate decision (written only when Pedestrians.InnovGate: 1): kf_id stamp track status tested dof d2 dt pred_stamp chain_idx consec_rej.
        static void DumpGateLog(const std::string &path);

        // Writes the optimised person states of free keyframes back. Call only after the BA succeeded.
        static void WriteBack(const PedGraph &g, Map *pMap);

        // Process-wide totals of person vertices / edges ever created (the flag-off check: both must stay 0).
        static void Counters(long &vertices, long &edges);

        // Last written estimate of every (keyframe, track) ever optimised, with the keyframe pose at that write (survives culling and
        // map resets; the final map export only holds keyframes that are still alive). Hexfloat text, ordered by (keyframe id, track).
        // Columns: kf_id stamp track px py pz vx vy vz tx ty tz qx qy qz qw (Twc)
        static void DumpLog(const std::string &path);
        // P9-H A3.1: ped_log_first.txt, the first write-back of every (map, epoch, kf, track); DumpLog (last write) is unchanged
        static void DumpFirstLog(const std::string &path);
        // P9-H A3.1: one pedestrian-state write as WriteBack does it: overwrites the last-write record (kf, track), keeps the first-write record (map, epoch, kf, track). WriteBack calls it; the unit test calls it.
        static void RecordWrite(unsigned long mapId, unsigned long epoch, unsigned long kfId, int track, double stamp, const Eigen::Matrix<double, 6, 1> &x,
                                const Eigen::Matrix<double, 7, 1> &twc, double rootU, double rootV, double lpx, double maskH);

        // Per-factor-type accounting (P9-C2 step 2). Call after the solve: counts, per type, the edges created in this call and the
        // ones inside their robust threshold; keeps one record per call and process-wide totals.
        static void Account(const PedGraph &g, const char *kind, double stamp);
        static void DumpCounters(const std::string &path); // CSV: one row per BA call + a `total` row
    };
} // namespace ORB_SLAM3

#endif
