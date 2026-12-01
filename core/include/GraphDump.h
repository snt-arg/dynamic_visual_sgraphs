/**
 * 30 Nov (21:30 order, logging only): Debug.GraphDump 0 | 1 (optional, default 0). With 1, every LocalInertialBA call writes one record before and one
 * after the solve to the file named by the environment variable P9_GRAPH_DUMP (required when the key is 1), compressed by an external `gzip -1`
 * process fed through a pipe (no new library). The estimate is untouched: edge errors are computed into a saved/restored copy of each edge's error
 * buffer, robust weights come from robustify() (pure), and every buffer is reserved once at the first call (no per-call heap allocation).
 *
 * Stream (little endian, packed): "GDMP" u32 version(1), u16 nPedTypes, per type {u16 id, u8 len, chars}; then records:
 *   'T' u16 id u8 len chars                                    a new edge type (C++ typeid name), first time it appears
 *   'P' (pre)  u32 call u64 mapId u32 curKf f64 stamp
 *              u32 nK  {i32 vid u32 kf f64 stamp u8 fixed f32 twc[7] (t xyz, q xyzw)}
 *              u32 nP  {i32 vid u32 mp u8 fixed u8 cat u16 nObs f32 xyz[3]}         cat bits: 1 dynamic (never set: System.PedestrianMasks drops those
 *                                                                                    keypoints at extraction), 2 anchor floor candidate, 4 accepted anchor
 *                                                                                    floor point (vertex of an anchor edge), 8 gated (v2.1)
 *              u32 nO  {i32 vid u8 kind u8 fixed i32 a i32 b u8 dim f32 est[dim]}  kind 0 velocity, 1 gyro bias, 2 acc bias (a = kf), 3 pedestrian state
 *                                                                                    (a = track, b = kf; est = p xyz, v xyz), 4 pedestrian bias (a = track),
 *                                                                                    5 level (a = level id; est = height), 9 other
 *              u32 nE  {u16 type u8 level u8 nv i32 vid[nv] f32 werr f32 w}         werr = sqrt(chi2) (whitened), w = robust-kernel weight (1 without kernel)
 *              u32 nG  {u32 kf u32 mp i32 track f32 e}                              anchor observations rejected by the v2.1 gate (no edge)
 *              f32 activeRobustChi2 (before)
 *   'Q' (post) u32 call, then in the order of the preceding 'P': nK x f32 twc[7], nP x f32 xyz[3], nO x f32 est[dim], nE x {f32 werr f32 w},
 *              u8 failed (the BA's own convergence check), f32 activeRobustChi2 (after)
 */
#ifndef GRAPHDUMP_H
#define GRAPHDUMP_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <opencv2/core/persistence.hpp>
#include <Eigen/Core>

#include "G2oTypes.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "PedestrianBA.h"
#include "PedestrianFactors.h"
#include "Thirdparty/g2o/g2o/core/sparse_optimizer.h"

extern char **environ;

namespace ORB_SLAM3
{
    namespace gdump
    {
        struct State
        {
            bool on = false;
            int fd = -1;
            pid_t pid = 0;
            std::mutex m;
            unsigned char *buf = nullptr;
            size_t n = 0, cap = 0;
            const std::type_info *types[200];
            int ntypes = 0;
            uint32_t call = 0;
            // reserved once (no reallocation): anchor candidates / accepted points of the current call, gated observations, ped edge -> type
            std::vector<uint64_t> cand, acc;
            struct Gated { uint32_t kf, mp; int32_t track; float e; };
            std::vector<Gated> gated;
            std::vector<std::pair<const void *, uint16_t>> pedType;
            // the order of the last 'P' record (vertex / edge pointers), re-used by 'Q'
            std::vector<g2o::OptimizableGraph::Vertex *> vK, vP, vO;
            std::vector<g2o::OptimizableGraph::Edge *> vE;
            std::vector<uint16_t> eT;
            std::vector<double> saveErr;
        };
        inline State &S()
        {
            static State s;
            return s;
        }
        inline bool On() { return S().on; }

        enum PedTypeId : uint16_t { T_ROOT = 0, T_RANGE, T_WNA, T_FOOT, T_T1, T_T2, T_FLOOR, T_BIAS, T_LVPT, T_PLAT, T_ANCHOR, T_VELPRIOR, N_PED_TYPES };
        inline const char *PedTypeName(int i)
        {
            static const char *n[] = {"ped_root", "ped_range", "ped_wna", "ped_foot", "ped_stance_t1", "ped_stance_t2", "ped_floor", "ped_bias",
                                      "ped_level_f2", "ped_level_platform", "ped_anchor", "ped_velocity_prior"};
            return n[i];
        }

        inline void Flush()
        {
            State &s = S();
            size_t off = 0;
            while (off < s.n)
            {
                const ssize_t w = ::write(s.fd, s.buf + off, s.n - off);
                if (w <= 0)
                    throw std::runtime_error("[GraphDump] write to the gzip pipe failed");
                off += static_cast<size_t>(w);
            }
            s.n = 0;
        }
        inline void Put(const void *p, size_t len)
        {
            State &s = S();
            if (s.n + len > s.cap)
                Flush();
            std::memcpy(s.buf + s.n, p, len);
            s.n += len;
        }
        template <class T> inline void P(T v) { Put(&v, sizeof(T)); }

        inline void Close()
        {
            State &s = S();
            if (!s.on || s.fd < 0)
                return;
            std::lock_guard<std::mutex> lk(s.m);
            Flush();
            ::close(s.fd);
            s.fd = -1;
            int st = 0;
            ::waitpid(s.pid, &st, 0);
        }

        // Reads Debug.GraphDump (System constructor, before any thread). Nothing else happens when the key is absent or 0.
        inline void Configure(cv::FileStorage &fs)
        {
            State &s = S();
            const cv::FileNode k = fs["Debug.GraphDump"];
            s.on = !k.empty() && static_cast<int>(k) != 0;
            if (!s.on)
                return;
            const char *path = std::getenv("P9_GRAPH_DUMP");
            if (!path || !*path)
                throw std::runtime_error("[GraphDump] Debug.GraphDump: 1 requires the environment variable P9_GRAPH_DUMP (output file)");
            int pfd[2];
            if (::pipe(pfd) != 0)
                throw std::runtime_error("[GraphDump] pipe() failed");
            posix_spawn_file_actions_t fa;
            posix_spawn_file_actions_init(&fa);
            posix_spawn_file_actions_adddup2(&fa, pfd[0], 0);
            posix_spawn_file_actions_addclose(&fa, pfd[1]);
            posix_spawn_file_actions_addopen(&fa, 1, path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
            char a0[] = "gzip", a1[] = "-1", a2[] = "-c";
            char *argv[] = {a0, a1, a2, nullptr};
            if (posix_spawnp(&s.pid, "gzip", &fa, nullptr, argv, environ) != 0)
                throw std::runtime_error("[GraphDump] could not start gzip");
            posix_spawn_file_actions_destroy(&fa);
            ::close(pfd[0]);
            s.fd = pfd[1];
            s.cap = 64u << 20;
            s.buf = static_cast<unsigned char *>(std::malloc(s.cap));
            s.cand.reserve(1u << 20);
            s.acc.reserve(1u << 18);
            s.gated.reserve(1u << 18);
            s.pedType.reserve(1u << 20);
            s.vK.reserve(1u << 12);
            s.vP.reserve(1u << 20);
            s.vO.reserve(1u << 18);
            s.vE.reserve(1u << 22);
            s.eT.reserve(1u << 22);
            s.saveErr.reserve(64);
            std::atexit(Close);
            Put("GDMP", 4);
            P<uint32_t>(1);
            P<uint16_t>(N_PED_TYPES);
            for (int i = 0; i < N_PED_TYPES; ++i)
            {
                const char *nm = PedTypeName(i);
                P<uint16_t>(static_cast<uint16_t>(i));
                P<uint8_t>(static_cast<uint8_t>(std::strlen(nm)));
                Put(nm, std::strlen(nm));
            }
            std::cout << "[GraphDump] ON: LocalInertialBA graph before/after each solve -> " << path << " (gzip -1)" << std::endl;
        }

        // PedestrianBA (v2 / v2.1 anchor path): note this call's floor candidates and gated observations (no-op when off)
        inline void NoteAnchorCandidate(uint64_t mp)
        {
            State &s = S();
            if (s.on && s.cand.size() < s.cand.capacity())
                s.cand.push_back(mp);
        }
        // v2.2 (unary anchor edge, no point vertex): the accepted floor point of an edge
        inline void NoteAnchorAccepted(uint64_t mp)
        {
            State &s = S();
            if (s.on && s.acc.size() < s.acc.capacity())
                s.acc.push_back(mp);
        }
        inline void NoteAnchorGated(uint32_t kf, uint32_t mp, int32_t track, double e)
        {
            State &s = S();
            if (s.on && s.gated.size() < s.gated.capacity())
                s.gated.push_back({kf, mp, track, static_cast<float>(e)});
        }

        inline uint16_t EdgeType(g2o::OptimizableGraph::Edge *e)
        {
            State &s = S();
            auto it = std::lower_bound(s.pedType.begin(), s.pedType.end(), std::make_pair(static_cast<const void *>(e), uint16_t(0)),
                                       [](const std::pair<const void *, uint16_t> &a, const std::pair<const void *, uint16_t> &b) { return a.first < b.first; });
            if (it != s.pedType.end() && it->first == static_cast<const void *>(e))
                return it->second;
            const std::type_info &ti = typeid(*e);
            for (int i = 0; i < s.ntypes; ++i)
                if (*s.types[i] == ti)
                    return static_cast<uint16_t>(100 + i);
            if (s.ntypes >= 200)
                return 99;
            s.types[s.ntypes] = &ti;
            const uint16_t id = static_cast<uint16_t>(100 + s.ntypes++);
            const char *nm = ti.name();
            const size_t L = std::min<size_t>(std::strlen(nm), 255);
            P<char>('T');
            P<uint16_t>(id);
            P<uint8_t>(static_cast<uint8_t>(L));
            Put(nm, L);
            return id;
        }

        // whitened error and robust weight from a saved/restored copy of the edge's error buffer (the edge's own state is left as it was)
        inline void EdgeErr(g2o::OptimizableGraph::Edge *e, float &werr, float &w)
        {
            const int D = e->dimension();
            double save[32];
            double *ed = e->errorData();
            if (D > 32 || !ed)
            {
                werr = NAN;
                w = NAN;
                return;
            }
            std::memcpy(save, ed, sizeof(double) * D);
            e->computeError();
            const double chi = e->chi2();
            werr = static_cast<float>(std::sqrt(std::max(0.0, chi)));
            if (e->robustKernel())
            {
                Eigen::Vector3d rho;
                e->robustKernel()->robustify(chi, rho);
                w = static_cast<float>(rho[1]);
            }
            else
                w = 1.f;
            std::memcpy(ed, save, sizeof(double) * D);
        }

        inline void PoseTwc(g2o::OptimizableGraph::Vertex *v, float out[7])
        {
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            if (auto *vp = dynamic_cast<VertexPose *>(v))
            {
                R = vp->estimate().Rcw[0];
                t = vp->estimate().tcw[0];
            }
            else
            {
                std::fill(out, out + 7, NAN);
                return;
            }
            const Eigen::Matrix3d Rwc = R.transpose();
            const Eigen::Vector3d c = -Rwc * t;
            const Eigen::Quaterniond q(Rwc);
            out[0] = float(c.x()); out[1] = float(c.y()); out[2] = float(c.z());
            out[3] = float(q.x()); out[4] = float(q.y()); out[5] = float(q.z()); out[6] = float(q.w());
        }

        inline int OtherEst(g2o::OptimizableGraph::Vertex *v, float est[6])
        {
            if (auto *x = dynamic_cast<ped::VertexPedState *>(v))
            {
                for (int i = 0; i < 6; ++i)
                    est[i] = float(x->estimate()(i));
                return 6;
            }
            if (auto *x = dynamic_cast<g2o::BaseVertex<3, Eigen::Vector3d> *>(v))
            {
                for (int i = 0; i < 3; ++i)
                    est[i] = float(x->estimate()(i));
                return 3;
            }
            if (auto *x = dynamic_cast<g2o::BaseVertex<1, double> *>(v))
            {
                est[0] = float(x->estimate());
                return 1;
            }
            return 0;
        }

        // 'P': called after initializeOptimization + computeActiveErrors, before optimize. kfs = every keyframe whose pose vertex is in `opt`
        // (id = mnId); points = the local map points (vertex id = mnId + mpBase); inertial vertices are maxKFid + 3 kf + 1..3.
        template <class KA, class KB, class KC, class MPList>
        inline void Pre(g2o::SparseOptimizer &opt, KeyFrame *pKF, const KA &kfsA, const KB &kfsB, const KC &kfsC, const MPList &points, unsigned long mpBase,
                        unsigned long maxKFid, const PedGraph *pg, double chi2Before)
        {
            State &s = S();
            if (!s.on)
                return;
            std::lock_guard<std::mutex> lk(s.m);
            s.vK.clear(); s.vP.clear(); s.vO.clear(); s.vE.clear(); s.eT.clear(); s.pedType.clear(); // acc: notes from this call's PedestrianBA::Add are kept
            std::sort(s.cand.begin(), s.cand.end());
            if (pg)
            {
                for (int t = 0; t < PedGraph::NTYPES; ++t)
                    for (auto *e : pg->byType[t])
                        if (s.pedType.size() < s.pedType.capacity())
                            s.pedType.push_back({static_cast<const void *>(e), static_cast<uint16_t>(t)});
                for (auto *e : pg->velPriors)
                    if (s.pedType.size() < s.pedType.capacity())
                        s.pedType.push_back({static_cast<const void *>(e), uint16_t(T_VELPRIOR)});
                for (auto *e : pg->anchors)
                {
                    if (s.pedType.size() < s.pedType.capacity())
                        s.pedType.push_back({static_cast<const void *>(e), uint16_t(T_ANCHOR)});
                    auto *pv0 = e->vertices().size() > 0 ? dynamic_cast<g2o::VertexSBAPointXYZ *>(e->vertex(0)) : nullptr;
                    if (pv0 && s.acc.size() < s.acc.capacity())
                        s.acc.push_back(static_cast<uint64_t>(pv0->id()) - mpBase);
                }
                std::sort(s.pedType.begin(), s.pedType.end(), [](const std::pair<const void *, uint16_t> &a, const std::pair<const void *, uint16_t> &b) { return a.first < b.first; });
                std::sort(s.acc.begin(), s.acc.end());
            }
            // edge types first: a new type's 'T' record must precede the 'P' record
            for (auto *he : opt.edges())
            {
                auto *e = static_cast<g2o::OptimizableGraph::Edge *>(he);
                s.vE.push_back(e);
                s.eT.push_back(EdgeType(e));
            }
            const uint32_t call = s.call++;
            P<char>('P');
            P<uint32_t>(call);
            P<uint64_t>(static_cast<uint64_t>(pKF->GetMap() ? pKF->GetMap()->GetId() : 0));
            P<uint32_t>(static_cast<uint32_t>(pKF->mnId));
            P<double>(pKF->mTimeStamp);
            // keyframes
            uint32_t nK = 0;
            auto countK = [&](KeyFrame *k) { if (opt.vertex(static_cast<int>(k->mnId))) ++nK; };
            for (KeyFrame *k : kfsA) countK(k);
            for (KeyFrame *k : kfsB) countK(k);
            for (KeyFrame *k : kfsC) countK(k);
            P<uint32_t>(nK);
            auto putK = [&](KeyFrame *k) {
                auto *v = static_cast<g2o::OptimizableGraph::Vertex *>(opt.vertex(static_cast<int>(k->mnId)));
                if (!v)
                    return;
                s.vK.push_back(v);
                float twc[7];
                PoseTwc(v, twc);
                P<int32_t>(v->id()); P<uint32_t>(static_cast<uint32_t>(k->mnId)); P<double>(k->mTimeStamp); P<uint8_t>(v->fixed() ? 1 : 0);
                Put(twc, sizeof(twc));
            };
            for (KeyFrame *k : kfsA) putK(k);
            for (KeyFrame *k : kfsB) putK(k);
            for (KeyFrame *k : kfsC) putK(k);
            // map points
            uint32_t nP = 0;
            for (MapPoint *mp : points)
                if (opt.vertex(static_cast<int>(mp->mnId + mpBase)))
                    ++nP;
            P<uint32_t>(nP);
            for (MapPoint *mp : points)
            {
                auto *v = dynamic_cast<g2o::VertexSBAPointXYZ *>(opt.vertex(static_cast<int>(mp->mnId + mpBase)));
                if (!v)
                    continue;
                s.vP.push_back(v);
                uint8_t cat = 0;
                if (std::binary_search(s.cand.begin(), s.cand.end(), static_cast<uint64_t>(mp->mnId)))
                    cat |= 2;
                if (std::binary_search(s.acc.begin(), s.acc.end(), static_cast<uint64_t>(mp->mnId)))
                    cat |= 4;
                for (const auto &g : s.gated)
                    if (g.mp == mp->mnId)
                    {
                        cat |= 8;
                        break;
                    }
                const Eigen::Vector3d x = v->estimate();
                const float xyz[3] = {float(x.x()), float(x.y()), float(x.z())};
                P<int32_t>(v->id()); P<uint32_t>(static_cast<uint32_t>(mp->mnId)); P<uint8_t>(v->fixed() ? 1 : 0); P<uint8_t>(cat);
                P<uint16_t>(static_cast<uint16_t>(std::min(mp->Observations(), 65535)));
                Put(xyz, sizeof(xyz));
            }
            // other vertices (inertial, pedestrian, levels): every vertex not already written
            const int kfMax = static_cast<int>(maxKFid);
            for (auto &kv : opt.vertices())
            {
                auto *v = static_cast<g2o::OptimizableGraph::Vertex *>(kv.second);
                const int id = v->id();
                if (id <= kfMax && dynamic_cast<VertexPose *>(v))
                    continue;
                if (dynamic_cast<g2o::VertexSBAPointXYZ *>(v) && id >= static_cast<int>(mpBase))
                    continue;
                s.vO.push_back(v);
            }
            std::sort(s.vO.begin(), s.vO.end(), [](g2o::OptimizableGraph::Vertex *a, g2o::OptimizableGraph::Vertex *b) { return a->id() < b->id(); });
            P<uint32_t>(static_cast<uint32_t>(s.vO.size()));
            for (auto *v : s.vO)
            {
                const int id = v->id();
                uint8_t kind = 9;
                int32_t a = -1, b = -1;
                if (id > kfMax && id <= kfMax + 3 * kfMax + 3 && !dynamic_cast<ped::VertexPedState *>(v))
                {
                    const int r = id - kfMax - 1;
                    kind = static_cast<uint8_t>(r % 3);
                    a = r / 3;
                }
                if (pg)
                {
                    for (const auto &h : pg->states)
                        if (h.v == v) { kind = 3; a = h.track; b = static_cast<int32_t>(h.kf->mnId); break; }
                    for (const auto &h : pg->biases)
                        if (h.v == v) { kind = 4; a = h.track; break; }
                    for (const auto &h : pg->levels)
                        if (h.v == v) { kind = 5; a = h.id; break; }
                }
                float est[6];
                const int dim = OtherEst(v, est);
                P<int32_t>(id); P<uint8_t>(kind); P<uint8_t>(v->fixed() ? 1 : 0); P<int32_t>(a); P<int32_t>(b); P<uint8_t>(static_cast<uint8_t>(dim));
                Put(est, sizeof(float) * dim);
            }
            // edges
            P<uint32_t>(static_cast<uint32_t>(s.vE.size()));
            for (size_t ie = 0; ie < s.vE.size(); ++ie)
            {
                auto *e = s.vE[ie];
                const uint16_t ty = s.eT[ie];
                float werr, w;
                EdgeErr(e, werr, w);
                const size_t nv = e->vertices().size();
                P<uint16_t>(ty); P<uint8_t>(static_cast<uint8_t>(std::min(e->level(), 255))); P<uint8_t>(static_cast<uint8_t>(nv));
                for (size_t i = 0; i < nv; ++i)
                    P<int32_t>(e->vertex(i) ? static_cast<g2o::OptimizableGraph::Vertex *>(e->vertex(i))->id() : -1);
                P<float>(werr); P<float>(w);
            }
            P<uint32_t>(static_cast<uint32_t>(s.gated.size()));
            for (const auto &g : s.gated)
            {
                P<uint32_t>(g.kf); P<uint32_t>(g.mp); P<int32_t>(g.track); P<float>(g.e);
            }
            P<float>(static_cast<float>(chi2Before));
            s.cand.clear();
            s.gated.clear();
            s.acc.clear();
        }

        // 'Q': after optimize, before the outlier checks; same vertex / edge order as the 'P' record
        inline void Post(bool failed, double chi2After)
        {
            State &s = S();
            if (!s.on)
                return;
            std::lock_guard<std::mutex> lk(s.m);
            P<char>('Q');
            P<uint32_t>(s.call - 1);
            for (auto *v : s.vK)
            {
                float twc[7];
                PoseTwc(v, twc);
                Put(twc, sizeof(twc));
            }
            for (auto *v : s.vP)
            {
                const Eigen::Vector3d x = static_cast<g2o::VertexSBAPointXYZ *>(v)->estimate();
                const float xyz[3] = {float(x.x()), float(x.y()), float(x.z())};
                Put(xyz, sizeof(xyz));
            }
            for (auto *v : s.vO)
            {
                float est[6];
                const int dim = OtherEst(v, est);
                Put(est, sizeof(float) * dim);
            }
            for (auto *e : s.vE)
            {
                float werr, w;
                EdgeErr(e, werr, w);
                P<float>(werr); P<float>(w);
            }
            P<uint8_t>(failed ? 1 : 0);
            P<float>(static_cast<float>(chi2After));
        }
    } // namespace gdump
} // namespace ORB_SLAM3

#endif
