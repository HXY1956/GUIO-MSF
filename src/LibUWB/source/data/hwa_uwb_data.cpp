#include "hwa_uwb_data.h"
using namespace hwa_uwb;

uwb_data::uwb_data()
    :base_data(),
    _node_num(0)

{
    id_type(ID_TYPE::UWBDATA);
}

int uwb_data::add_uwb(const double& t, const std::string& id, const UWB_NODE& node)
{
    std::lock_guard<std::mutex> lk(_data_mutex);
    _alldata.operator[](t)[id] = node;
    id_alldata.operator[](id)[t] = node;
    id_alldata_copy.operator[](id)[t] = node;
    return 1;
}

bool uwb_data::load(const hwa_base::base_time& crt, double dt, hwa_map_id_uwbnode& val)
{
    std::lock_guard<std::mutex> lk(_data_mutex);
    double t = crt.sow() + crt.dsec();

    std::map<double, hwa_map_id_uwbnode>::iterator it = _alldata.lower_bound(t);

    if (it != _alldata.end() && fabs(t - it->first) <= dt && it->first >= t)
    {
        val = it->second;
        return true;
    }
    else return false;
}

bool uwb_data::load(const hwa_base::base_time& crt, double dt, hwa_map_id_uwbnode& val, double& intv)
{
    std::lock_guard<std::mutex> lk(_data_mutex);
    double t = crt.sow() + crt.dsec();

    std::map<double, hwa_map_id_uwbnode>::iterator it = _alldata.lower_bound(t);

    if (it != _alldata.end() && fabs(t - it->first) <= dt && it->first >= t)
    {

        intv = -(it->first - (++it)->first);
        --it;

        val = it->second;
        return true;
    }
    else return false;
}

bool uwb_data::loadUWB(const double& t, const double& intv, hwa_map_id_uwbnode& val)
{
    std::lock_guard<std::mutex> lk(_data_mutex);
    val.clear();
    double threshold = 0.4;

    for (int i = 0; i < _node_num; i++)
    {
        const std::string& id = _nodes[i];
        double min_dist = intv;
        auto series_it = id_alldata.find(id);
        if (series_it == id_alldata.end())
            continue;
        const hwa_map_time_uwbnode& series = series_it->second;
        hwa_map_time_uwbnode::const_iterator it = series.lower_bound(t - intv);
        while (1)
        {
            if (it == series.end() || it->first - t > threshold * intv)
                break;
            if (fabs(t - it->first) <= threshold * intv)
            {
                if (fabs(t - it->first) < min_dist)
                {
                    min_dist = fabs(t - it->first);
                    //std::cerr << std::fixed<<setprecision(3)<<it->first << std::endl;
                    val[id] = it->second;
                    //break;
                }
            }
            it++;
        }
    }

    if (val.size() < 3 && _nodes.size() >= 3 && iflag && (t - floor(t) < 0.005 || ceil(t) - t < 0.005)) {
        std::vector<std::pair<std::string, double>> node;
        for (auto iter : _nodes) {
            if (val.find(iter) != val.end()) continue;
            if (!interpolation(id_alldata[iter], t)) continue;
            val[iter] = id_alldata[iter][t];
            node.push_back({ iter,val[iter].range });
            if (val.size() >= 3) break;
        }
        std::cout << "Time: " << t << " Interpolation Done; " << std::endl;
        for (auto i : node) {
            std::cout << "Node " << i.first << " Range: " << i.second << std::endl;
        }
    }

    return val.size() > 0 ? true : false;
}

bool uwb_data::loadRangeSamples(const double& t_beg, const double& t_end,
                                std::map<std::string, hwa_uwb_sample_series>& out) const
{
    out.clear();
    std::lock_guard<std::mutex> lk(_data_mutex);
    for (const auto& per_anchor : id_alldata_copy)
    {
        const std::string& id = per_anchor.first;
        const hwa_map_time_uwbnode& series = per_anchor.second;
        hwa_map_time_uwbnode::const_iterator it = series.lower_bound(t_beg);
        hwa_uwb_sample_series samples;
        for (; it != series.end() && it->first <= t_end; ++it)
            samples.emplace_back(it->first, it->second);
        if (!samples.empty())
            out[id] = std::move(samples);
    }
    return !out.empty();
}

bool uwb_data::eraseBefore(const std::string& id, const double& t_cut)
{
    std::lock_guard<std::mutex> lk(_data_mutex);

    bool touched = false;
    auto anchor_it = id_alldata_copy.find(id);
    if (anchor_it != id_alldata_copy.end())
    {
        hwa_map_time_uwbnode& series = anchor_it->second;
        hwa_map_time_uwbnode::iterator it = series.upper_bound(t_cut);
        if (it != series.begin())
        {
            series.erase(series.begin(), it);
            touched = true;
        }
    }
    return touched;
}

void uwb_data::add_nodes(const std::vector<std::string>& nodes)
{
    std::lock_guard<std::mutex> lk(_data_mutex);
    _nodes = nodes;
    _node_num = nodes.size();
    return;
}

bool uwb_data::interpolation(hwa_map_time_uwbnode& df, double t) {
    std::vector<std::pair<double, double>> T;
    hwa_map_time_uwbnode::iterator it = df.lower_bound(t);
    hwa_map_time_uwbnode::iterator it_before, it_after;
    double t_min, del_t0, del_t1;
    double v = vel.norm();
    if (it != df.end()) {
        for (int i = 0; i < 4; i++) {
            it_before = it;  it_before--; if (it_before == df.end()) it_before = it;
            it_after = it;  it_after++; if (it_after == df.end()) it_after = it;
            del_t0 = -it_before->first + it->first;
            del_t1 = it_after->first - it->first;
            if (abs(it_before->second.range - it->second.range) < 3 * v * del_t0 || abs(it_after->second.range - it->second.range) < 3 * v * del_t1) {
                T.push_back({ it->first, it->second.range });
                t_min = it->first;
            }
            else {
                i--;
            }
            if (it == df.begin()) break;
            --it;
        }
    }
    it = df.lower_bound(t);
    if (it != df.end()) {
        for (int i = 0; i < 2; i++) {
            ++it;
            if (it == df.end()) break;
            it_before = it;  it_before--; if (it_before == df.end()) it_before = it;
            it_after = it;  it_after++; if (it_after == df.end()) it_after = it;
            del_t0 = -it_before->first + it->first;
            del_t1 = it_after->first - it->first;
            if (abs(it_before->second.range - it->second.range) < 3 * v * del_t0 || abs(it_after->second.range - it->second.range) < 3 * v * del_t1) {
                T.push_back({ it->first, it->second.range });
            }
            else {
                i--;
            }
        }
    }

    for (auto& iter : T) {
        iter.first -= t_min;
    }
    double mean_cost = 0;
    double range = prediction(T, 2, t - t_min, mean_cost);
    std::cout << t << " mean_cost: " << mean_cost << std::endl;

    if (range > 1000) return false;

    UWB_NODE tmp;
    tmp.range = range;
    if (t < 33210)
        tmp.noise = 0.03;
    else
        tmp.noise = noise;
    //tmp.noise = mean_cost;
    tmp.SNR = -20.0 * log10(tmp.noise);
    tmp.rxRSSI = tmp.SNR - 86.9897;
    tmp.fpRSSI = tmp.SNR - 86.9897;
    df[t] = tmp;

    return true;
}

double hwa_uwb::prediction(std::vector<std::pair<double, double>> points, int degree, double x, double& mean_cost) {
    size_t n = points.size();
    Matrix A(n, degree + 1);
    Vector b(n);
    mean_cost = 0;

    for (size_t i = 0; i < n; ++i) {
        double x = points[i].first;
        double y = points[i].second;
        b(i) = y;
        for (int j = 0; j <= degree; ++j) {
            A(i, j) = std::pow(x, j);
        }
    }

    Vector coefficients = A.colPivHouseholderQr().solve(b);

    double y_predict = 0.0;
    double y;

    for (size_t i = 0; i < n; i++) {
        y = 0;
        for (size_t j = 0; j < coefficients.size(); ++j) {
            y += coefficients[j] * std::pow(points[i].first, j);
        }
        mean_cost += abs(y - points[i].second);
    }
    mean_cost /= n;

    for (size_t i = 0; i < coefficients.size(); ++i) {
        y_predict += coefficients[i] * std::pow(x, i);
    }

    return y_predict;
}

double hwa_uwb::calcUwbRobustScore(
    const std::vector<std::pair<double, double>>& measurements,
    double& target_residual,
    double sigma_floor)
{
    const size_t N = measurements.size();

    if (N < 3)
    {
        throw std::invalid_argument(
            "measurements size must be >= 3");
    }

    if (sigma_floor < 0.0)
    {
        throw std::invalid_argument(
            "sigma_floor must be >= 0");
    }

    const size_t target_idx = N - 1;
    const size_t fit_num = N - 1;

    /*
     * =========================================================
     * 使用前 N-1 个点做一次函数拟合
     *
     *       range = a * t + b
     *
     * 使用第一个时间戳作为时间参考，避免时间戳过大。
     * =========================================================
     */

    const double t0 = measurements.front().first;

    Eigen::MatrixXd A(fit_num, 2);
    Eigen::VectorXd y(fit_num);

    for (size_t i = 0; i < fit_num; ++i)
    {
        const double tau =
            measurements[i].first - t0;

        A(i, 0) = tau;
        A(i, 1) = 1.0;

        y(i) = measurements[i].second;
    }

    /*
     * =========================================================
     * 最小二乘拟合
     * =========================================================
     */

    const Eigen::Vector2d coeff =
        A.colPivHouseholderQr().solve(y);

    const double a = coeff(0);
    const double b = coeff(1);

    std::vector<double> residuals;
    residuals.reserve(fit_num);

    for (size_t i = 0; i < fit_num; ++i)
    {
        const double tau =
            measurements[i].first - t0;

        const double prediction =
            a * tau + b;

        const double residual =
            measurements[i].second - prediction;

        residuals.push_back(residual);
    }

    double residual_mean = 0.0;

    for (const double r : residuals)
    {
        residual_mean += r;
    }

    residual_mean /= static_cast<double>(residuals.size());

    /*
     * =========================================================
     * 计算残差标准差
     *
     * 使用 sample standard deviation
     *
     * sigma = sqrt(
     *     sum((r_i - mean)^2) / (N - 1)
     * )
     * =========================================================
     */

    double variance = 0.0;

    if (residuals.size() > 1)
    {
        for (const double r : residuals)
        {
            const double diff =
                r - residual_mean;

            variance += diff * diff;
        }

        variance /=
            static_cast<double>(
                residuals.size() - 1);
    }

    const double residual_sigma =
        std::sqrt(variance);

    const double robust_sigma =
        std::max(
            residual_sigma,
            sigma_floor);

    const double target_tau =
        measurements[target_idx].first - t0;

    const double target_prediction =
        a * target_tau + b;

    target_residual =
        measurements[target_idx].second -
        target_prediction;

    /*
     * =========================================================
     * Z-score
     * =========================================================
     */

    const double z_score =
        std::abs(target_residual) /
        robust_sigma;

    return z_score;
}

void uwb_data::calRobustScore()
{
    constexpr int HISTORY_NUM = 5;

    constexpr double Z_THRESHOLD = 3.0;
    constexpr double RESIDUAL_THRESHOLD = 2.0;
    constexpr double SIGMA_FLOOR = 0.05;

    for (auto& ids : id_alldata)
    {
        auto& series = ids.second;

        for (auto it = series.begin();
            it != series.end();
            ++it)
        {
            /*
             * 已经判定为 NLOS 的点
             * 永远不再参与后续计算
             */

            if (it->second.isNlos)
                continue;

            /*
             * =================================================
             * 收集最近的 HISTORY_NUM 个有效历史点
             * =================================================
             */

            std::vector<std::pair<double, double>> measurements;
            measurements.reserve(HISTORY_NUM + 1);

            auto hist_it = it;

            int history_count = 0;

            while (hist_it != series.begin() &&
                history_count < HISTORY_NUM)
            {
                --hist_it;

                if (hist_it->second.range <= 0.0)
                    continue;

                if (hist_it->second.isNlos)
                    continue;

                measurements.emplace_back(
                    hist_it->first,
                    hist_it->second.range);

                ++history_count;
            }

            if (history_count < HISTORY_NUM)
            {
                it->second.robust_score = 0.0;
                it->second.predict_residual = 0.0;
                continue;
            }

            std::reverse(
                measurements.begin(),
                measurements.end());

            if (it->second.range <= 0.0)
            {
                it->second.robust_score = 0.0;
                it->second.predict_residual = 0.0;
                it->second.isNlos = true;
                continue;
            }

            measurements.emplace_back(
                it->first,
                it->second.range);

            const double z_score =
                hwa_uwb::calcUwbRobustScore(
                    measurements,
                    it->second.predict_residual,
                    SIGMA_FLOOR);

            it->second.robust_score = z_score;

            if (z_score > Z_THRESHOLD &&
                std::abs(it->second.predict_residual)
                > RESIDUAL_THRESHOLD)
            {
                it->second.isNlos = true;
            }
        }
    }
}

void uwb_data::printNlosMeasurements() const
{
    std::cout << "========== NLOS UWB Measurements ==========" << std::endl;

    for (const auto& [id, series] : id_alldata)
    {
        for (const auto& [timestamp, node] : series)
        {
            if (!node.isNlos)
                continue;

            std::cout
                << "ID: " << id
                << ", Timestamp: " << std::fixed << std::setprecision(6)
                << timestamp
                << ", Range: " << std::fixed << std::setprecision(4)
                << node.range
                << ", RobustScore: " << std::fixed << std::setprecision(4)
                << node.robust_score
                << ", PredictResidual: " << std::fixed << std::setprecision(4)
                << node.predict_residual
                << std::endl;
        }
    }

    std::cout << "============================================" << std::endl;
}