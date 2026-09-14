#ifndef hwa_fgo_uwb_processer_h
#define hwa_fgo_uwb_processer_h

#include "hwa_set_proc.h"
#include "hwa_set_uwb.h"
#include "hwa_base_Time.h"
#include "hwa_base_filter.h"
#include "hwa_base_TimeCost.h"
#include "hwa_base_posetrans.h"
#include "hwa_uwb_proc.h"
#include "hwa_uwb_data.h"
#include "hwa_uwb_coder.h"
#include "hwa_fgo_baseprocesser.h"

using namespace hwa_uwb;

namespace hwa_fgo{
    class uwbprocesser : public baseprocesser, public uwb_proc{
    public:
        explicit uwbprocesser(const baseprocesser& B, base_data* data = nullptr);
        explicit uwbprocesser(std::shared_ptr<set_base> gset, std::string site, base_log spdlog = nullptr, base_data* data = nullptr, base_time _beg = FIRST_TIME, base_time _end = LAST_TIME);
        ~uwbprocesser();
        MEAS_TYPE _getPOS(base_time uwbt, base_posdata::data_pos& pos, MEAS_INFO& m) override;
        int ProcessOneEpoch() override;
        bool _init() override;
        bool _time_valid(base_time instime) override;
        void timesynchronization(base_time t) override;
        bool load_data() override;
        void _addResidualBlocks(ceres::Problem& problem) override;
        void _addMarginInfo() override;
        void slide_window() override;
        void _fgo_double_to_vector() override {};
        void _fgo_vector_to_double() override {};
        const Triple get_lever() { return lever; }
        int get_anchor_number(){ return valid_node.size(); }
        Triple get_site_pos() { return _pos; }
        double get_pdop() { return uwb_pdop; }

        /**
         * @brief Align the UWB measurements stored near a camera keyframe to
         * that keyframe's sliding-window node.
         *
         * For every configured anchor whose map holds raw samples inside
         * [t_kf - 0.2, t_kf + 0.2]:
         *   1. physical gating (SNR/range) plus an INS-prediction gross-error
         *      rejection;
         *   2. n > 1 valid samples -> interpolate the range to t_kf (linear
         *      for two samples, low-order Lagrange otherwise);
         *   3. n == 1 valid sample -> keep the measurement at its own time and
         *      the factor applies a V_kf * dt correction;
         *   4. when <estimate_nlos> is on, a joint per-keyframe NLOS bias
         *      estimate decides between keeping, bias-correcting and dropping
         *      each anchor;
         *   5. consumed samples (and everything older/inside the window) are
         *      erased from the per-anchor maps to guarantee single-shot usage.
         *
         * @return number of range factors aligned to this keyframe.
         */
        int alignKeyframeUwb(double t_kf, int node_index);

        int uwbFactorCount() const { return static_cast<int>(uwb_factor_obs_.size()); }

        /**
         * @brief Switch the UWB measurement model.
         *
         * independent=true  : UWB inserts its own sliding-window nodes every
         *                     <uwb ts> period and attaches range factors to
         *                     them (used by the INS_FIRST UI refinement).
         * independent=false : UWB never inserts nodes; range factors are only
         *                     attached to camera keyframes (normal unified
         *                     operation).
         */
        void setIndependentMode(bool on) { _independent_node_mode = on; }
        bool independentMode() const { return _independent_node_mode; }

        /**
         * @brief Posterior UWB factor screening after a full-window solve.
         *
         * Residuals are evaluated with the freshly optimized node states
         * (normalized by each factor's sigma):
         *   - norm >= hard threshold: the factor is removed;
         *   - norm >= soft threshold: sigma is inflated once (weight down);
         *   - otherwise: kept.
         *
         * @return number of factors dropped or re-weighted (0 => stable).
         */
        int uwbPosteriorScreening();

        bool _anchor_alignment(Triple& _dt);

        /**
         * @brief Run the standalone UWB position filter for one epoch and
         * return the tag (antenna) ECEF position.
         *
         * Unlike _getPOS() this never touches the INS state, so it is safe
         * to call while a sliding window is being propagated.  Used by the
         * VIO_FIRST absolute-frame alignment to accumulate the absolute
         * track over a horizon longer than the window.
         *
         * @param[in]  t        requested epoch
         * @param[out] pos      tag ECEF position
         * @param[out] sigma    isotropic 1-sigma of pos [m]
         * @param[out] epoch    epoch actually solved (snapped to the data)
         * @return true when a solution was produced
         */
        bool sampleAbsPosition(const base_time& t, Triple& pos, double& sigma, double& epoch);

    private:
        struct UwbFactorObs
        {
            int node = -1;              ///< sliding-window frame index (VIS keyframe)
            std::string anchor;         ///< anchor id (debug)
            Eigen::Vector3d anchor_ecef = Eigen::Vector3d::Zero();
            double range = 0.0;         ///< range used by the factor
            double sigma = 1.0;         ///< measurement std
            double dt = 0.0;            ///< t_meas - t_kf (0 => interpolated)
            int samples_used = 0;       ///< debug
            bool sigma_inflated = false; ///< already down-weighted once
        };

        double _rangeStd(const hwa_uwb::UWB_NODE& node);
        bool _predictRange(const Eigen::Vector3d& Pk, const Eigen::Vector3d& Vk,
                           const Eigen::Matrix3d& Rk, double dt,
                           const Eigen::Vector3d& anchor_ecef, double& pred) const;
        double _interpRangeTo(double t_target,
                              const std::vector<std::pair<double, double>>& points,
                              const std::vector<double>& sigmas, double& out_sigma,
                              bool& ok) const;
        int _alignKeyframeUwbSimple(
            double t_kf, int node_index,
            const std::map<std::string, hwa_uwb_sample_series>& samples,
            const std::map<std::string, Triple>& anchor_info);
        // SDP(NLOS) aware path: builds a virtual epoch at the keyframe time
        // and jointly estimates per-anchor NLOS biases mu (>=0) with a loose
        // INS prior, then keeps / bias-corrects / rejects each anchor.
        int _alignKeyframeUwbSdp(
            double t_kf, int node_index,
            const std::map<std::string, hwa_uwb_sample_series>& samples,
            const std::map<std::string, Triple>& anchor_info);

        Triple lever;
        double uwb_pdop;
        double kUwbAlignWindow;      ///< one-sided window (s)
        double kUwbSkip;      ///< skip (s)
		double _preMeasTime = -1.0;  ///< last UWB epoch processed (sow+dsec)
        std::vector<UwbFactorObs> uwb_factor_obs_;
        std::map<std::string, std::ofstream> _outfile;
        bool time_lock = false;
        bool _independent_node_mode = false;
    };
}

#endif // DEBUG

