#include "hwa_fgo_uwbprocesser.h"
#include "hwa_set_ign.h"
#include "hwa_base_globaltrans.h"
#include "hwa_fgo_factor_uwb_range.h"

using namespace std;

namespace hwa_fgo{
    namespace {
        // --- per-keyframe joint NLOS residual blocks ------------------------
        // These mirror hwa_uwb::CostFunctor / CostFunctor_xb used by
        // uwb_proc::nlos_est()/Optimization():
        //   cost_i = (range_i - ||x - anchor_i|| - mu_i)^2 + gamma_i * |mu_i|
        struct UwbSdpRangeCost
        {
            UwbSdpRangeCost(double gamma,
                            const Eigen::Vector3d& anchor,
                            double range)
                : gamma_(gamma), anchor_(anchor), range_(range) {}

            template <typename T>
            bool operator()(const T* const x, const T* const mu, T* res) const
            {
                const T dx = x[0] - T(anchor_(0));
                const T dy = x[1] - T(anchor_(1));
                const T dz = x[2] - T(anchor_(2));
                const T d = sqrt(dx * dx + dy * dy + dz * dz);
                res[0] = (T(range_) - d - mu[0]) * (T(range_) - d - mu[0]) +
                          T(gamma_) * ceres::abs(mu[0]);
                return true;
            }

            double gamma_;
            Eigen::Vector3d anchor_;
            double range_;
        };

        // position prior used when <pred_constraint> is on
        // (mirror of CostFunctor_xb)
        struct UwbSdpXPrior
        {
            UwbSdpXPrior(double alpha, const Eigen::Vector3d& x0)
                : alpha_(alpha), x0_(x0) {}
            template <typename T>
            bool operator()(const T* const x, T* res) const
            {
                res[0] = T(alpha_) * (ceres::abs(x[0] - T(x0_(0))) +
                                      ceres::abs(x[1] - T(x0_(1))) +
                                      ceres::abs(x[2] - T(x0_(2))));
                return true;
            }
            double alpha_;
            Eigen::Vector3d x0_;
        };
    }

    uwbprocesser::uwbprocesser(const baseprocesser& B, base_data* data) : baseprocesser(B, UWB_NODE), uwb_proc(_gset.get(), _name, data) {
        make_dir("output\\range.txt");
        make_dir("output\\position.txt");
        make_dir("output\\pdop.txt");
        make_dir("output\\enudop.txt");
        std::ofstream("output\\range.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\position.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\pdop.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\enudop.txt", std::ios::out | std::ios::trunc);
        _outfile["range"].open("output\\range.txt", std::ios::app);
        _outfile["position"].open("output\\position.txt", std::ios::app);
        _outfile["pdop"].open("output\\pdop.txt", std::ios::app);
        _outfile["enudop"].open("output\\enudop.txt", std::ios::app);
        beg.from_secs(dynamic_cast<set_uwb*>(_gset.get())->start());
        end.from_secs(dynamic_cast<set_uwb*>(_gset.get())->end());
        TimeStamp = beg;
        lever = dynamic_cast<set_ign*>(_gset.get())->uwb_lever();
        kUwbAlignWindow = dynamic_cast<set_uwb*>(_gset.get())->align_window();
        kUwbSkip = 2 * kUwbAlignWindow;
        uwbdata->printNlosMeasurements();
    };

    uwbprocesser::uwbprocesser(std::shared_ptr<set_base> gset, std::string site, base_log spdlog, base_data* data, base_time _beg, base_time _end) : baseprocesser(gset, spdlog, site, UWB_NODE, _beg, _end), uwb_proc(gset.get(), site, data)
    {
        make_dir("output\\range.txt");
        make_dir("output\\position.txt");
        make_dir("output\\pdop.txt");
        make_dir("output\\enudop.txt");
        std::ofstream("output\\range.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\position.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\pdop.txt", std::ios::out | std::ios::trunc);
        std::ofstream("output\\enudop.txt", std::ios::out | std::ios::trunc);
        _outfile["range"].open("output\\range.txt", std::ios::app);
        _outfile["position"].open("output\\position.txt", std::ios::app);
        _outfile["pdop"].open("output\\pdop.txt", std::ios::app);
        _outfile["enudop"].open("output\\enudop.txt", std::ios::app);
        beg.from_secs(dynamic_cast<set_uwb*>(_gset.get())->start());
        end.from_secs(dynamic_cast<set_uwb*>(_gset.get())->end());
        TimeStamp = beg;
        lever = dynamic_cast<set_ign*>(_gset.get())->uwb_lever();
        kUwbAlignWindow = dynamic_cast<set_uwb*>(_gset.get())->align_window();
        kUwbSkip = 2 * kUwbAlignWindow;
        uwbdata->printNlosMeasurements();
    };

    uwbprocesser::~uwbprocesser() {
        _outfile["range"].close();
        _outfile["position"].close();
        _outfile["pdop"].close();
        _outfile["enudop"].close();
    };

    void uwbprocesser::timesynchronization(base_time t) {
        if (TimeStamp < t) {
            int nEpo = round(t.diff(TimeStamp) / _ts);
            if (_ts > 1) {
                TimeStamp.add_secs(int(_ts * nEpo));  //  < 1Hz data
            }
            else {
                TimeStamp.add_dsec(_ts * nEpo);       //  >=1Hz data
            }
        }
    }

    bool uwbprocesser::_time_valid(base_time inst)
    {
        double crt = inst.sow() + inst.dsec();
        while (inst.diff(TimeStamp) >= _ts)
        {
            if (_ts > 1) TimeStamp.add_secs(int(_ts));  // =<1Hz data
            else         TimeStamp.add_dsec(_ts);       //  >1Hz data
        }

        if (abs(inst.diff(TimeStamp)) < 1e-3) {
            time_lock = true;
            return true;
        }

        if (time_lock) {
            time_lock = false;
            return false;
        }

        if ((abs(inst.diff(TimeStamp)) < _shm->delay && inst >= TimeStamp))
            return true;
        return false;
    }

    MEAS_TYPE uwbprocesser::_getPOS(base_time uwbt, base_posdata::data_pos& pos, MEAS_INFO& m)
    {
        MEAS_TYPE res_type;
        double crt = uwbt.sow() + uwbt.dsec();
        base_time runEpoch = uwbt;
        int irc = uwb_proc::ProcessOneEpoch(runEpoch);
        if (irc < 0) {
            return MEAS_TYPE::NO_MEAS;
        }

        m.MeasVel = Eigen::Vector3d::Zero(); m.MeasPos = _get_pos(); m.tmeas = crt;
        m._Cov_MeasVn = Eigen::Vector3d::Zero(); m._Cov_MeasPos = _get_pos_std().cwiseProduct(_get_pos_std());

        _sins->pos = Cart2Geod(m.MeasPos, false);
        _sins->vn = Cen(_sins->pos).transpose() * m.MeasVel;

        res_type = MEAS_TYPE::POS_MEAS;
        if (!double_eq(m.MeasVel.norm(), 0.0))
            res_type = POS_VEL_MEAS;

        pos.pos = _get_pos();
        pos.t = crt;
        pos.vn = Eigen::Vector3d::Zero();

        return res_type;
    }

    bool uwbprocesser::_init() {
        return true;
    }

    bool uwbprocesser::load_data() {
        return _prepareData(TimeStamp);
    }

    double uwbprocesser::_rangeStd(const hwa_uwb::UWB_NODE& node)
    {
        double sigma = meas_range_std;
        switch (_get_wgt_type())
        {
        case hwa_uwb::UWB_WEIGHT::EQUAL:
            sigma = meas_range_std;
            break;
        case hwa_uwb::UWB_WEIGHT::SNR:
        {
            double w = pow(10.0, -node.SNR / 10.0);
            // w = std::max(1.0, std::min(w, 1e4));
            sigma = meas_range_std * sqrt(w);
            break;
        }
        case hwa_uwb::UWB_WEIGHT::ANTIRANGE:
            sigma = 0.1;
            break;
        case hwa_uwb::UWB_WEIGHT::SUCCESSRATE:
            sigma = node.successrate > 1e-6 ? 1.0 / (node.successrate * 5.0) : 10.0;
            break;
        default:
            sigma = meas_range_std;
            break;
        }
        sigma = std::max(best_range_std, std::min(sigma, 5.0));
        return sigma;
    }

    bool uwbprocesser::_predictRange(const Eigen::Vector3d& Pk,
                                     const Eigen::Vector3d& Vk,
                                     const Eigen::Matrix3d& Rk,
                                     double dt,
                                     const Eigen::Vector3d& anchor_ecef,
                                     double& pred) const
    {
        Eigen::Vector3d tag_ecef = Pk + Vk * dt + Rk * lever;
        pred = (tag_ecef - anchor_ecef).norm();
        return pred > 0.0;
    }

    double uwbprocesser::_interpRangeTo(double t_target,
        const std::vector<std::pair<double, double>>& points,
        const std::vector<double>& sigmas,
        double& out_sigma,
        bool& ok) const
    {
        ok = false;
        out_sigma = 0.0;
        if (points.size() < 2) return 0.0;

        // ---- 1. 去重：时间戳相同则对 range 与 sigma 一起平均 ----
        std::vector<std::pair<double, double>> pts;
        std::vector<double> sig;
        pts.reserve(points.size());
        sig.reserve(points.size());

        for (size_t k = 0; k < points.size(); ++k)
        {
            double s = (k < sigmas.size()) ? sigmas[k] : 0.0;

            if (!pts.empty() && fabs(pts.back().first - points[k].first) < 1e-9)
            {
                // 简单平均（若需按方差加权可换成 1/sigma^2 加权）
                pts.back().second = 0.5 * (pts.back().second + points[k].second);
                sig.back() = 0.5 * (sig.back() + s);
            }
            else
            {
                pts.emplace_back(points[k].first, points[k].second);
                sig.push_back(s);
            }
        }
        if (pts.size() < 2) return 0.0;

        // ---- 2. 两样本：线性插值 + 方差传播 ----
        if (pts.size() == 2)
        {
            double t0 = pts[0].first, t1 = pts[1].first;
            double dt01 = t1 - t0;

            double r, w;
            if (fabs(dt01) < 1e-9)
            {
                r = 0.5 * (pts[0].second + pts[1].second);
                w = 0.5;
            }
            else
            {
                w = (t_target - t0) / dt01;
                r = pts[0].second + (pts[1].second - pts[0].second) * w;
            }

            // 方差传播
            double s0 = sig[0], s1 = sig[1];
            out_sigma = std::sqrt((1.0 - w) * (1.0 - w) * s0 * s0
                + w * w * s1 * s1);

            if (r > 0.0 && r < 500.0 && std::isfinite(r))
            {
                ok = true;
                return r;
            }
            out_sigma = 0.0;
            return 0.0;
        }

        // ---- 3. n > 2：拉格朗日多项式（最多 5 个最近样本）----
        const size_t kMaxDegree = 5;
        size_t n = pts.size();
        size_t keep = std::min(n, kMaxDegree);
        size_t beg = (n > keep) ? (n - keep) : 0;

        std::vector<std::pair<double, double>> sel(pts.begin() + beg, pts.begin() + beg + keep);
        std::vector<double>                   selSig(sig.begin() + beg, sig.begin() + beg + keep);

        double lag = 0.0;
        double var = 0.0;                 // 用方差累加，最后开方

        for (size_t i = 0; i < sel.size(); ++i)
        {
            double li = 1.0;
            for (size_t j = 0; j < sel.size(); ++j)
            {
                if (i == j) continue;
                li *= (t_target - sel[j].first) / (sel[i].first - sel[j].first);
            }
            lag += li * sel[i].second;
            var += li * li * selSig[i] * selSig[i];
        }

        if (lag > 0.0 && lag < 500.0 && std::isfinite(lag))
        {
            out_sigma = std::sqrt(var);
            ok = true;
            return lag;
        }

        out_sigma = 0.0;
        return 0.0;
    }

    int uwbprocesser::alignKeyframeUwb(double t_kf, int node_index)
    {
        if (uwbdata == nullptr)
            return 0;
        if (node_index < 0 || node_index >= _fgo_info->rover_count)
            return 0;

        std::map<std::string, hwa_uwb_sample_series> samples;

        if(t_kf - _preMeasTime < kUwbSkip)
            return 0;

        if (!uwbdata->loadRangeSamples(t_kf - kUwbAlignWindow, t_kf + kUwbAlignWindow, samples))
            return 0;

        _preMeasTime = t_kf;

        std::map<std::string, Triple> anchor_info = _get_anchor_info();

        // estimate_nlos=true runs the joint per-keyframe NLOS (SDP-style)
        // cleaning; otherwise keep the plain INS-prediction path untouched.
        if (SDP)
            return _alignKeyframeUwbSdp(t_kf, node_index, samples, anchor_info);
        return _alignKeyframeUwbSimple(t_kf, node_index, samples, anchor_info);
    }

    int uwbprocesser::_alignKeyframeUwbSimple(
        double t_kf, int node_index,
        const std::map<std::string, hwa_uwb_sample_series>& samples,
        const std::map<std::string, Triple>& anchor_info)
    {
        Eigen::Vector3d Pk = _fgo_info->_Ps[node_index];
        Eigen::Vector3d Vk = _fgo_info->_Vs[node_index];
        Eigen::Matrix3d Rk = _fgo_info->_Rs[node_index];
        const double t_consume = t_kf + kUwbAlignWindow;

        double outlier_thresh = max_res_norm > 0.0 ? max_res_norm : 4.0;
        outlier_thresh = std::max(outlier_thresh, 3.0 * meas_range_std);

        int added = 0;
        for (const auto& per_anchor : samples)
        {
            const std::string& anchor_id = per_anchor.first;
            const hwa_uwb_sample_series& series = per_anchor.second;

            // Anchor without known coordinates can not be used; consume the
            // samples so they are not re-scanned at every later keyframe.
            auto ai = anchor_info.find(anchor_id);
            if (ai == anchor_info.end())
            {
                // never usable: consume the samples so they are not re-scanned
                // at every later keyframe
                uwbdata->eraseBefore(anchor_id, t_consume);
                continue;
            }
            Eigen::Vector3d anchor_ecef(ai->second(0), ai->second(1), ai->second(2));

            // 1) INS-pose-based outlier rejection
            std::vector<std::pair<double, double>> valid;   // (t, range)
            std::vector<double> valid_sigma;
            for (const auto& s : series)
            {
                double dt_s = s.first - t_kf;
                double pred = 0.0;
                _predictRange(Pk, Vk, Rk, dt_s, anchor_ecef, pred);

                if (fabs(s.second.range - pred) <= outlier_thresh || !s.second.isNlos)
                {
                    valid.emplace_back(s.first, s.second.range);
                    valid_sigma.push_back(_rangeStd(s.second));
                }
            }

            // 2/3) interpolate to the keyframe time or keep a single sample
            UwbFactorObs obs;
            obs.node = node_index;
            obs.anchor = anchor_id;
            obs.anchor_ecef = anchor_ecef;
            obs.samples_used = static_cast<int>(valid.size());

            if (valid.empty())
            {
                uwbdata->eraseBefore(anchor_id, t_consume);
                continue;
            }

            if (valid.size() == 1)
            {
                obs.range = valid[0].second;
                obs.dt = valid[0].first - t_kf;   // <= 0
                obs.sigma = valid_sigma[0];
            }
            else
            {
                bool interp_ok = false;
                double sigma;
                double range_kf = _interpRangeTo(t_kf, valid, valid_sigma, sigma, interp_ok);
                if (!interp_ok)
                {
                    uwbdata->eraseBefore(anchor_id, t_consume);
                    continue;
                }
                //double pred_kf = 0.0;
                //_predictRange(Pk, Vk, Rk, 0.0, anchor_ecef, pred_kf);
                //if (fabs(range_kf - pred_kf) > outlier_thresh)
                //{
                //    uwbdata->eraseBefore(anchor_id, t_consume);
                //    continue;
                //}
                obs.range = range_kf;
                obs.dt = 0.0;              // already at the keyframe time
                obs.sigma = sigma;
            }

            uwb_factor_obs_.push_back(obs);
            added++;

            uwbdata->eraseBefore(anchor_id, t_consume);
        }

        if (added > 0)
        {
            std::cout << "[UWB] keyframe t=" << std::fixed << std::setprecision(3)
                      << t_kf << " node=" << node_index
                      << " aligned factors=" << added << std::endl;
        }
        return added;
    }

    int uwbprocesser::_alignKeyframeUwbSdp(
        double t_kf, int node_index,
        const std::map<std::string, hwa_uwb_sample_series>& samples,
        const std::map<std::string, Triple>& anchor_info)
    {
        const double t_consume = t_kf + kUwbAlignWindow;
        Eigen::Vector3d Pk = _fgo_info->_Ps[node_index];
        Eigen::Vector3d Vk = _fgo_info->_Vs[node_index];
        Eigen::Matrix3d Rk = _fgo_info->_Rs[node_index];
        const Eigen::Vector3d x0 = Pk + Rk * lever;

        double outlier_thresh = max_res_norm > 0.0 ? max_res_norm : 4.0;
        outlier_thresh = std::max(outlier_thresh, 3.0 * meas_range_std);
        // loose physical gate: gross errors never reach the NLOS estimator
        const double gross_gate = std::max(12.0, 3.0 * outlier_thresh);

        struct Cand
        {
            std::string id;
            Eigen::Vector3d anchor;
            double range_meas = 0.0;   // range kept for the graph factor
            double range_kf = 0.0;     // range referred to the keyframe time
            double sigma = 1.0;
            double dt = 0.0;           // measurement time - keyframe time
        };
        std::vector<Cand> cands;
        std::vector<std::string> seen_anchors;

        for (const auto& per_anchor : samples)
        {
            const std::string& anchor_id = per_anchor.first;
            const hwa_uwb_sample_series& series = per_anchor.second;
            seen_anchors.push_back(anchor_id);
            auto ai = anchor_info.find(anchor_id);
            if (ai == anchor_info.end())
                continue;
            const Eigen::Vector3d anchor_ecef(ai->second(0), ai->second(1), ai->second(2));

            // same physical gating as the legacy pre-process (SNR/range), plus
            // an INS-based gross-error gate; moderate NLOS biases are kept so
            // that the joint estimator below can separate them.
            std::vector<std::pair<double, double>> valid;
            std::vector<double> sigmas;
            for (const auto& s : series)
            {
                if (s.second.range > range_lim || s.second.SNR < snr_lim)
                    continue;
                double dt_s = s.first - t_kf;
                double pred = 0.0;
                _predictRange(Pk, Vk, Rk, dt_s, anchor_ecef, pred);
                if (fabs(s.second.range - pred) > gross_gate && s.second.isNlos)
                    continue;
                valid.emplace_back(s.first, s.second.range);
                sigmas.push_back(_rangeStd(s.second));
            }
            if (valid.empty())
                continue;

            Cand c;
            c.id = anchor_id;
            c.anchor = anchor_ecef;

            if (valid.size() == 1)
            {
                // single sample: keep it at its own time; only the virtual
                // keyframe range is computed with the velocity correction.
                c.range_meas = valid[0].second;
                c.dt = valid[0].first - t_kf;
                const Eigen::Vector3d dir = anchor_ecef - x0;
                const double d = dir.norm();
                if (d > 1e-9)
                    c.range_kf = c.range_meas - (dir / d).dot(Vk * c.dt);
                else
                    c.range_kf = c.range_meas;
            }
            else
            {
                bool ok = false;
                double sigma;
                double range_kf = _interpRangeTo(t_kf, valid, sigmas, sigma, ok);
                if (!ok)
                    continue;
                c.range_kf = c.range_meas = range_kf;
                c.dt = 0.0;
                c.sigma = sigma;
            }
            cands.push_back(c);
        }

        // a joint NLOS estimate needs at least three anchors; otherwise fall
        // back to the plain per-anchor path.
        if (cands.size() < 3)
            return _alignKeyframeUwbSimple(t_kf, node_index, samples, anchor_info);

        // ---- joint NLOS bias estimation (mirror of nlos_est/Optimization) --
        const size_t n = cands.size();
        std::vector<double> res0(n, 0.0);       // raw per-anchor residuals
        double max_res = 0.0;
        for (size_t i = 0; i < n; ++i)
        {
            res0[i] = fabs(cands[i].range_kf - (x0 - cands[i].anchor).norm());
            max_res = std::max(max_res, res0[i]);
        }
        std::vector<double> norm_res(n, 0.0);   // normalized residuals
        if (max_res > 1e-9)
            for (size_t i = 0; i < n; ++i)
                norm_res[i] = res0[i] / max_res;

        // adaptive per-anchor penalty gamma_i (same switch as Optimization)
        std::vector<double> gamma_i(n, 1.0);
        for (size_t i = 0; i < n; ++i)
        {
            switch (penal)
            {
            case hwa_uwb::PenalType::EXP:
                gamma_i[i] = gama * exp(-exp_parameter * norm_res[i]);
                break;
            case hwa_uwb::PenalType::LINEAR:
                gamma_i[i] = norm_res[i] > 1e-6 ? gama / norm_res[i] : 1e4;
                break;
            case hwa_uwb::PenalType::LOG:
                gamma_i[i] = gama / log(1.0 + norm_res[i] + log_parameter);
                break;
            case hwa_uwb::PenalType::SIGMOID:
            default:
            {
                if (res0[i] < sigmoid_threshold)
                {
                    const double ratio = std::max(res0[i] / sigmoid_threshold, 1e-9);
                    gamma_i[i] = gama * exp(sigmoid_parameter / ratio - sigmoid_parameter);
                    gamma_i[i] = std::min(1e4, gamma_i[i]);
                }
                else
                {
                    const double ratio = res0[i] / sigmoid_threshold;
                    gamma_i[i] = gama * exp(-sigmoid_parameter * ratio + sigmoid_parameter);
                    gamma_i[i] = std::max(1e-4, gamma_i[i]);
                }
                break;
            }
            }
        }

        // nlos_est() starts mu from an arithmetic sequence 0..residual and
        // keeps the best combination.  Enumerating all combinations per
        // keyframe is too expensive, so the two endpoints (LOS start and
        // full-bias start) are solved and the lower-cost one is kept.
        auto runSolve = [&](const std::vector<double>& mu_init) {
            std::vector<double> mu_local = mu_init;    // size n, stable address
            double x_local[3] = { x0.x(), x0.y(), x0.z() };

            ceres::Problem problem;
            problem.AddParameterBlock(x_local, 3);
            for (size_t i = 0; i < n; ++i)
            {
                problem.AddParameterBlock(&mu_local[i], 1);
                ceres::CostFunction* cf =
                    new ceres::AutoDiffCostFunction<UwbSdpRangeCost, 1, 3, 1>(
                        new UwbSdpRangeCost(gamma_i[i], cands[i].anchor,
                                            cands[i].range_kf));
                problem.AddResidualBlock(cf, nullptr, x_local, &mu_local[i]);
            }
            if (pred_constraint && penal != hwa_uwb::PenalType::EXP)
            {
                ceres::CostFunction* prior =
                    new ceres::AutoDiffCostFunction<UwbSdpXPrior, 1, 3>(
                        new UwbSdpXPrior(alpha, x0));
                problem.AddResidualBlock(prior, nullptr, x_local);
            }

            ceres::Solver::Options options;
            options.linear_solver_type = ceres::DENSE_QR;
            options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
            options.max_num_iterations = 80;
            options.function_tolerance = 1e-8;
            options.gradient_tolerance = 1e-8;
            options.parameter_tolerance = 1e-8;
            options.minimizer_progress_to_stdout = false;
            ceres::Solver::Summary summary;
            ceres::Solve(options, &problem, &summary);
            return std::make_pair(summary.final_cost, std::move(mu_local));
        };

        auto los_solution = runSolve(std::vector<double>(n, 0.0));
        auto bias_solution = runSolve(res0);
        std::vector<double> mu = (bias_solution.first < los_solution.first)
                                     ? std::move(bias_solution.second)
                                     : std::move(los_solution.second);

        // ---- classification: keep / bias-correct / drop ---------------------
        const double drop_m = std::max(2.5, 5.0 * meas_range_std);
        const double correct_m = std::max(0.15, 0.5 * meas_range_std);
        const double bias_extra_std = 0.25;

        int added = 0, corrected = 0, dropped = 0;
        for (size_t i = 0; i < cands.size(); ++i)
        {
            if (mu[i] >= drop_m)
            {
                dropped++;
                continue;
            }
            if (mu[i] >= correct_m)
            {
                cands[i].range_meas -= mu[i];
                cands[i].sigma = sqrt(cands[i].sigma * cands[i].sigma +
                                      bias_extra_std * bias_extra_std);
                corrected++;
            }

            UwbFactorObs obs;
            obs.node = node_index;
            obs.anchor = cands[i].id;
            obs.anchor_ecef = cands[i].anchor;
            obs.range = cands[i].range_meas;
            obs.sigma = cands[i].sigma;
            obs.dt = cands[i].dt;
            obs.samples_used = 1;
            uwb_factor_obs_.push_back(obs);
            added++;
        }

        for (const auto& id : seen_anchors)
            uwbdata->eraseBefore(id, t_consume);

        std::cout << "[UWB-SDP] keyframe t=" << std::fixed << std::setprecision(3)
                  << t_kf << " node=" << node_index
                  << " anchors=" << cands.size()
                  << " added=" << added
                  << " corrected=" << corrected
                  << " nlos_dropped=" << dropped
                  << std::endl;
        return added;
    }

    bool uwbprocesser::_anchor_alignment(Triple& _dt) {
        
        int node = 0;

        while (node < _fgo_info->rover_count) {
            double _time = _fgo_info->_Time[node];
            base_time target_t = base_time(TimeStamp.gwk(), _time);

            if (uwb_proc::ProcessOneEpoch(target_t) < 0) {
                node++;
                continue;
            }

            _dt = _get_pos() - _fgo_info->_Ps[node];
            return true;
        }

        return false;
    }

    bool uwbprocesser::sampleAbsPosition(const base_time& t, Triple& pos,
                                         double& sigma, double& epoch)
    {
        // ProcessOneEpoch() loads the raw samples of [t, t + ts) and runs the
        // standalone UWB position filter.  It never touches _sins, so the INS
        // mechanization is unaffected while the alignment track is built.
        base_time target = t;
        if (uwb_proc::ProcessOneEpoch(target) < 0)
            return false;

        pos = _get_pos();

        const Triple s = _get_pos_std();
        sigma = std::sqrt(std::max(1e-6,
            (s(0) * s(0) + s(1) * s(1) + s(2) * s(2)) / 3.0));

        epoch = target.sow() + target.dsec();
        return true;
    }

    int uwbprocesser::ProcessOneEpoch()
    {
        const int old_count = _fgo_info->rover_count;
        _set_frame_pose();
        int added = alignKeyframeUwb(dTime(), _node_index_copy().back());
        if (added == 0 && _fgo_info->rover_count > old_count)
            _delete_frame_pose();
        return added;
    }

    void uwbprocesser::_addResidualBlocks(ceres::Problem& problem)
    {
        if (uwb_factor_obs_.empty())
            return;

        std::cout << "UWB OBSERVATION NODES: ";
        for(auto i : _node_index_copy())
            std::cout << i << " ";
        std::cout << std::endl;
        std::cout << "UWB NODE MEASUREMENT SIZE DETIALS:\n";
        for (auto iter : uwb_factor_obs_) {
			std::cout << iter.node << " " << iter.anchor << " " << iter.range << iter.sigma;
        }
        std::cout << std::endl;

        ceres::LossFunction* loss_function = new ceres::CauchyLoss(1.0);
        for (const auto& obs : uwb_factor_obs_)
        {
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;

            Triple _vel = Eigen::Vector3d(_fgo_info->_para_speed_bias[obs.node][0],
                _fgo_info->_para_speed_bias[obs.node][1],
                _fgo_info->_para_speed_bias[obs.node][2]);

            // The anchor is an ECEF measurement, the pose below is the local
            // window pose (see _local_window in hwa_fgo_baseprocesser.h).
            const Triple anchor_local = _fgo_info->_local_window
                ? _fgo_info->_toLocal(obs.anchor_ecef) : obs.anchor_ecef;
            UwbRangeFactor* factor = new UwbRangeFactor(
                anchor_local, _vel, obs.range, lever, obs.dt, 1.0 / obs.sigma);
            problem.AddResidualBlock(factor, loss_function,
                _fgo_info->_para_pose[obs.node]);
        }

        //double cost_save = _fgo_info->cost;
        //std::vector<double> residuals;

        //problem.Evaluate(
        //    ceres::Problem::EvaluateOptions(),
        //    &_fgo_info->cost,
        //    &residuals,
        //    nullptr,
        //    nullptr);

        //std::cout
        //    << std::fixed
        //    << std::setprecision(10)
        //    << "uwb range cost: "
        //    << _fgo_info->cost - cost_save
        //    << std::endl;
    }

    void uwbprocesser::_addMarginInfo()
    {
        if (!_fgo_info->time_to_margin())
            return;

        const int drop = _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW
            ? _fgo_info->_margin_drop_index : 0;
        for (const auto& obs : uwb_factor_obs_)
        {
            if (obs.node != drop)
                continue;


            Triple _vel = Eigen::Vector3d(_fgo_info->_para_speed_bias[obs.node][0],
                _fgo_info->_para_speed_bias[obs.node][1],
                _fgo_info->_para_speed_bias[obs.node][2]);

            // The anchor is an ECEF measurement, the pose below is the local
            // window pose (see _local_window in hwa_fgo_baseprocesser.h).
            const Triple anchor_local = _fgo_info->_local_window
                ? _fgo_info->_toLocal(obs.anchor_ecef) : obs.anchor_ecef;
            UwbRangeFactor* factor = new UwbRangeFactor(
                anchor_local, _vel, obs.range, lever, obs.dt, 1.0 / obs.sigma);
            ResidualBlockInfo* residual_block_info = new ResidualBlockInfo(
                factor,
                new ceres::CauchyLoss(1.0),
                std::vector<double*>{_fgo_info->_para_pose[drop]},
                std::vector<int>{0});
            _fgo_info->marginalization_info->addResidualBlockInfo(residual_block_info);
        }
    }

    void uwbprocesser::slide_window()
    {
        if (uwb_factor_obs_.empty())
            return;

        const bool second_new =
            _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW;
        const int drop = second_new ? _fgo_info->_margin_drop_index : 0;
        const int last = drop + 1;
        for (auto& obs : uwb_factor_obs_)
        {
            if (obs.node < drop) continue;
            if (obs.node == last) obs.node = drop;
            else if (!second_new) --obs.node;
            else obs.node = -1;
        }

        uwb_factor_obs_.erase(
            std::remove_if(uwb_factor_obs_.begin(), uwb_factor_obs_.end(),
                           [](const UwbFactorObs& obs) { return obs.node < 0; }),
            uwb_factor_obs_.end());
    }

    int uwbprocesser::uwbPosteriorScreening()
    {
        if (uwb_factor_obs_.empty())
            return 0;

        // residual = (predicted_range - measured_range) / sigma
        const double kHardNorm = 8.0;   // >= -> drop the factor

        std::vector<size_t> drop;
        int changed = 0;
        for (size_t i = 0; i < uwb_factor_obs_.size(); ++i)
        {
            auto& obs = uwb_factor_obs_[i];
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;

            const Eigen::Vector3d Pk = Eigen::Vector3d(_fgo_info->_para_pose[obs.node][0], _fgo_info->_para_pose[obs.node][1], _fgo_info->_para_pose[obs.node][2]);
            const Eigen::Vector3d Vk = Eigen::Vector3d(_fgo_info->_para_speed_bias[obs.node][0], _fgo_info->_para_speed_bias[obs.node][1], _fgo_info->_para_speed_bias[obs.node][2]);
            const Eigen::Matrix3d Rk = Eigen::Quaterniond(_fgo_info->_para_pose[obs.node][6], _fgo_info->_para_pose[obs.node][3], _fgo_info->_para_pose[obs.node][4], _fgo_info->_para_pose[obs.node][5]).normalized().toRotationMatrix();
            const Eigen::Vector3d anchor_local = _fgo_info->_local_window
                ? Eigen::Vector3d(_fgo_info->_toLocal(obs.anchor_ecef)) : obs.anchor_ecef;
            const Eigen::Vector3d tag = Pk + Vk * obs.dt + Rk * lever;
            const double pred = (tag - anchor_local).norm();
            const double norm_res = fabs(pred - obs.range) / obs.sigma;

            if (norm_res >= 3.0 * obs.sigma)
            {
                drop.push_back(i);
                changed++;
            }
            else if (norm_res >= 1.5 * obs.sigma /* && !obs.sigma_inflated */ )
            {
                obs.sigma *= std::sqrt(barrior);
                //obs.sigma_inflated = true;
                changed++;
            }
        }

        for (auto it = drop.rbegin(); it != drop.rend(); ++it)
            uwb_factor_obs_.erase(uwb_factor_obs_.begin() + *it);

        if (changed > 0)
        {
            const int dropped = static_cast<int>(drop.size());
            std::cout << "[UWB-POST] posterior screening: changed=" << changed
                      << " dropped=" << dropped
                      << " sigma_inflated=" << (changed - dropped)
                      << std::endl;
        }
        return changed;
    }
}

