#include "GraphDump.h"

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cxxabi.h>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <typeinfo>
#include <unordered_map>

#include "G2oTypes.h"
#include "Thirdparty/g2o/g2o/core/jacobian_workspace.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel.h"

namespace ORB_SLAM3
{
    namespace
    {
        struct State
        {
            bool enabled = false;
            std::string dir;
            int every = 20;
            double eventWindowS = 2.0;
            double clock = 0;
            double lastEvent = -1e30;
            long calls = 0;
            long dumped = 0;
            std::mutex mtx;
        };
        State &S()
        {
            static State s;
            return s;
        }

        std::string Demangle(const char *n)
        {
            int st = 0;
            char *d = abi::__cxa_demangle(n, nullptr, nullptr, &st);
            std::string r = (st == 0 && d) ? d : n;
            std::free(d);
            return r;
        }

        template <class T> void Put(std::ostream &o, const T &x) { o.write(reinterpret_cast<const char *>(&x), sizeof(T)); }
        void PutStr(std::ostream &o, const std::string &s)
        {
            Put<uint16_t>(o, static_cast<uint16_t>(s.size()));
            o.write(s.data(), static_cast<std::streamsize>(s.size()));
        }
    } // namespace

    void GraphDump::Configure(cv::FileStorage &fs)
    {
        State &s = S();
        s.enabled = false, s.every = 20, s.eventWindowS = 2.0, s.clock = 0, s.lastEvent = -1e30, s.calls = 0, s.dumped = 0;
        const cv::FileNode n = fs["Debug.GraphDump"];
        s.enabled = !n.empty() && static_cast<int>(n) != 0;
        if (!s.enabled)
            return;
        const cv::FileNode d = fs["Debug.GraphDumpDir"];
        if (d.empty() || !d.isString())
            throw std::runtime_error("[GraphDump] Debug.GraphDump is set but Debug.GraphDumpDir is missing");
        s.dir = (std::string)d;
        const cv::FileNode e = fs["Debug.GraphDumpEvery"];
        if (!e.empty())
            s.every = static_cast<int>(e);
        const cv::FileNode w = fs["Debug.GraphDumpEventWindowS"];
        if (!w.empty())
            s.eventWindowS = static_cast<double>(w);
        std::string cmd = "mkdir -p '" + s.dir + "'";
        if (std::system(cmd.c_str()) != 0)
            throw std::runtime_error("[GraphDump] cannot create " + s.dir);
    }

    bool GraphDump::Enabled() { return S().enabled; }

    void GraphDump::SetClock(double stamp)
    {
        if (S().enabled)
            S().clock = stamp;
    }

    void GraphDump::NoteMapEvent(const char *kind)
    {
        State &s = S();
        if (!s.enabled)
            return;
        std::lock_guard<std::mutex> l(s.mtx);
        s.lastEvent = s.clock;
        std::ofstream ev(s.dir + "/events.txt", std::ios::app);
        ev << std::setprecision(17) << s.clock << " " << kind << "\n";
    }

    void GraphDump::Maybe(g2o::SparseOptimizer &opt, KeyFrame *pKF, const std::vector<KeyFrame *> &optKFs, const std::vector<KeyFrame *> &visKFs,
                          const std::vector<KeyFrame *> &fixedKFs, const PedGraph &pedGraph, bool pedEnabled)
    {
        State &s = S();
        if (!s.enabled)
            return;
        std::lock_guard<std::mutex> l(s.mtx);
        const long call = s.calls++;
        const bool periodic = (call % s.every) == 0;
        const bool nearEvent = (s.clock - s.lastEvent) <= s.eventWindowS;
        if (!periodic && !nearEvent)
            return;

        std::unordered_map<const g2o::OptimizableGraph::Edge *, int> fam; // pedestrian family per edge (PedGraph::Type), else -1
        if (pedEnabled)
            for (int t = 0; t < PedGraph::NTYPES; ++t)
                for (auto *e : pedGraph.byType[t])
                    fam[e] = t;

        char name[64];
        std::snprintf(name, sizeof(name), "/g_%06ld_kf%lu.bin", call, pKF->mnId);
        std::ofstream o(s.dir + name, std::ios::binary);
        o.write("P9FG1\0\0\0", 8);
        Put<int32_t>(o, static_cast<int32_t>(call));
        Put<double>(o, pKF->mTimeStamp);
        // vertices
        const auto &verts = opt.vertices();
        Put<uint32_t>(o, static_cast<uint32_t>(verts.size()));
        for (const auto &kv : verts)
        {
            auto *v = static_cast<g2o::OptimizableGraph::Vertex *>(kv.second);
            Put<int32_t>(o, v->id());
            Put<int32_t>(o, v->dimension());
            Put<uint8_t>(o, v->fixed() ? 1 : 0);
            Put<int32_t>(o, v->hessianIndex());
            PutStr(o, Demangle(typeid(*v).name()));
            std::vector<double> est;
            if (auto *vp = dynamic_cast<VertexPose *>(v))
            {
                const ImuCamPose &p = vp->estimate();
                Eigen::Matrix<double, 3, 3> R = p.Rwb;
                est.assign(R.data(), R.data() + 9);
                est.insert(est.end(), p.twb.data(), p.twb.data() + 3);
            }
            else if (v->minimalEstimateDimension() > 0)
            {
                est.resize(v->minimalEstimateDimension());
                if (!v->getMinimalEstimateData(est.data()))
                    est.clear();
            }
            Put<int32_t>(o, static_cast<int32_t>(est.size()));
            if (!est.empty())
                o.write(reinterpret_cast<const char *>(est.data()), static_cast<std::streamsize>(est.size() * sizeof(double)));
        }
        // edges: Jacobians evaluated at the solution
        const auto &edges = opt.activeEdges();
        Put<uint32_t>(o, static_cast<uint32_t>(edges.size()));
        g2o::JacobianWorkspace &ws = opt.jacobianWorkspace();
        std::vector<double> errSave;
        for (auto *e : edges)
        {
            // The BA's outlier test reads the cached edge error, which after Levenberg-Marquardt can still be the one of a rejected
            // trial step. The dump needs the error at the solution, so it recomputes it and restores the cache afterwards (behaviour-neutral).
            const int dim = e->dimension();
            errSave.assign(e->errorData(), e->errorData() + dim);
            e->computeError();
            const int nv = static_cast<int>(e->vertices().size());
            auto it = fam.find(e);
            Put<int32_t>(o, it == fam.end() ? -1 : it->second);
            PutStr(o, Demangle(typeid(*e).name()));
            Put<int32_t>(o, dim);
            Put<int32_t>(o, nv);
            for (int i = 0; i < nv; ++i)
                Put<int32_t>(o, e->vertices()[i]->id());
            o.write(reinterpret_cast<const char *>(e->errorData()), static_cast<std::streamsize>(dim * sizeof(double)));
            o.write(reinterpret_cast<const char *>(e->informationData()), static_cast<std::streamsize>(dim * dim * sizeof(double)));
            double rho[3] = {e->chi2(), 1.0, 0.0};
            Put<uint8_t>(o, e->robustKernel() ? 1 : 0);
            if (e->robustKernel())
            {
                Eigen::Vector3d r;
                e->robustKernel()->robustify(e->chi2(), r);
                rho[0] = r[0];
                rho[1] = r[1];
                rho[2] = r[2];
                Put<double>(o, e->robustKernel()->delta());
            }
            o.write(reinterpret_cast<const char *>(rho), sizeof(rho));
            e->linearizeOplus(ws);
            for (int i = 0; i < nv; ++i)
            {
                auto *v = static_cast<g2o::OptimizableGraph::Vertex *>(e->vertices()[i]);
                const int vd = v->dimension();
                Put<uint8_t>(o, v->fixed() ? 1 : 0);
                if (!v->fixed())
                    o.write(reinterpret_cast<const char *>(ws.workspaceForVertex(i)), static_cast<std::streamsize>(dim * vd * sizeof(double)));
            }
            std::copy(errSave.begin(), errSave.end(), e->errorData());
        }
        o.close();

        // sidecar: one JSON line per dump
        std::ostringstream js;
        js << std::setprecision(17) << "{\"call\":" << call << ",\"file\":\"" << (name + 1) << "\",\"kf\":" << pKF->mnId << ",\"stamp\":" << pKF->mTimeStamp
           << ",\"map\":" << pKF->GetMap()->GetId() << ",\"clock\":" << s.clock << ",\"last_event\":" << (s.lastEvent < -1e29 ? -1.0 : s.lastEvent)
           << ",\"reason\":\"" << (periodic ? (nearEvent ? "both" : "periodic") : "event") << "\",\"kfs\":[";
        bool first = true;
        auto emit = [&](const std::vector<KeyFrame *> &v, const char *role) {
            for (KeyFrame *k : v)
            {
                int nObs = 0;
                for (MapPoint *mp : k->GetMapPointMatches())
                    if (mp && !mp->isBad())
                        ++nObs;
                const int people = k->mpPedFrame ? static_cast<int>(k->mpPedFrame->obs.size()) : 0;
                js << (first ? "" : ",") << "{\"id\":" << k->mnId << ",\"stamp\":" << k->mTimeStamp << ",\"role\":\"" << role << "\",\"static_obs\":" << nObs
                   << ",\"people\":" << people << "}";
                first = false;
            }
        };
        emit(optKFs, "opt");
        emit(visKFs, "vis");
        emit(fixedKFs, "fixed");
        js << "]}\n";
        std::ofstream idx(s.dir + "/index.jsonl", std::ios::app);
        idx << js.str();
        ++s.dumped;
    }
} // namespace ORB_SLAM3
