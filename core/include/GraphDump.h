// P9-F: debug dump of the LocalInertialBA graph after optimisation. Inert unless `Debug.GraphDump: 1` is in the settings file.
//
// g2o's own save() is not implemented for the ORB-SLAM3 / pedestrian vertex and edge types (read/write return false), so the dump is a
// self-describing binary format holding exactly what an offline Gauss-Newton Hessian needs: for every active edge its family, error,
// information matrix, robust-kernel values (rho0, rho1, rho2 at the solution) and the Jacobian block of each non-fixed vertex (in the
// vertices' own update coordinates); for every vertex its id, dimension, fixed flag and, where available, its estimate.
// Layout: see GraphDump.cc (WriteGraph) and eval/phase9/P9-F/p9f_info_audit.py (reader).
#ifndef GRAPH_DUMP_H
#define GRAPH_DUMP_H

#include <string>
#include <vector>

#include <opencv2/core/core.hpp>

#include "KeyFrame.h"
#include "PedestrianBA.h"
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"

namespace ORB_SLAM3
{
    class GraphDump
    {
    public:
        // Reads Debug.GraphDump (0|1, default 0), Debug.GraphDumpDir, Debug.GraphDumpEvery (default 20), Debug.GraphDumpEventWindowS (default 2.0).
        static void Configure(cv::FileStorage &fs);
        static bool Enabled();
        // Sensor-time clock (image stamp of the frame being tracked) and map events (new map, map reset, loop correction, map merge).
        static void SetClock(double stamp);
        static void NoteMapEvent(const char *kind);
        // Call after optimizer.optimize() in LocalInertialBA: decides (every Nth call, plus calls within the event window after a map event) and writes.
        static void Maybe(g2o::SparseOptimizer &opt, KeyFrame *pKF, const std::vector<KeyFrame *> &optKFs, const std::vector<KeyFrame *> &visKFs,
                          const std::vector<KeyFrame *> &fixedKFs, const PedGraph &pedGraph, bool pedEnabled);
    };
} // namespace ORB_SLAM3

#endif
