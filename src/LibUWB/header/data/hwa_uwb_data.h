#ifndef hwa_uwb_data_h
#define hwa_uwb_data_h
#include "hwa_base_data.h"
#include "hwa_base_time.h"
#include "hwa_base_eigendef.h"
#include <mutex>

using namespace hwa_base;

namespace hwa_uwb
{
    struct UWB_NODE
    {
        double range = -1.0;
        double SNR = -100.0;
        double noise = -1.0;;
        double successrate = 0.0;
        double fpRSSI = -200, rxRSSI = -200;
        double robust_score = 0.0;
        double predict_residual;
        bool isNlos = false;
    };

    typedef std::map<std::string, UWB_NODE> hwa_map_id_uwbnode;
    typedef std::map<double, hwa_map_id_uwbnode> hwa_map_ti_uwbnode;
    typedef std::map<double, UWB_NODE> hwa_map_time_uwbnode;
    typedef std::map<std::string, hwa_map_time_uwbnode> hwa_map_it_uwbnode;
    typedef std::vector<std::pair<double, UWB_NODE>> hwa_uwb_sample_series;

    static double prediction(std::vector<std::pair<double, double>> points, int degree, double x, double& mean_cost);
    static double calcUwbRobustScore(
        const std::vector<std::pair<double, double>>& measurements, double& residual, double sigma_floor = 1e-3);

    class uwb_data : public hwa_base::base_data
    {
    public:
        /** @brief default constructor. */
        explicit uwb_data();

        /** @brief default destructor. */
        virtual ~uwb_data() {}

        int add_uwb(const double& t, const std::string& id, const UWB_NODE& node);

        /**
         * @brief
         *
         * @param nodes
         */
        void add_nodes(const std::vector<std::string>& nodes);

        bool interpolation(hwa_map_time_uwbnode& df, double t);
        /**
         * @brief
         *
         * @param crt
         * @param dt
         * @param val
         * @return true
         * @return false
         */
        bool load(const hwa_base::base_time& crt, double dt, hwa_map_id_uwbnode& val);

        /**
         * @brief
         *
         * @param crt
         * @param dt
         * @param val
         * @param intv
         * @return true
         * @return false
         */
        bool load(const hwa_base::base_time& crt, double dt, hwa_map_id_uwbnode& val, double& intv);

        /**
         * @brief
         *
         * @param t
         * @param intv
         * @param val
         * @return true
         * @return false
         */
        bool loadUWB(const double& t, const double& intv, hwa_map_id_uwbnode& val);

        /**
         * @brief Collect per-anchor raw measurements whose timestamps are in
         * [t_beg, t_end].  Each output entry is <anchor, [(time, UWB_NODE), ...]>
         * sorted ascending by time.  No entry is removed from the container.
         */
        bool loadRangeSamples(const double& t_beg, const double& t_end,
                              std::map<std::string, hwa_uwb_sample_series>& out) const;

        /**
         * @brief Consume (erase) every measurement of anchor @p id whose
         * timestamp is not greater than @p t_cut.
         *
         * Erasure happens in the anchor-indexed map, which is the
         * authoritative source used by loadUWB()/loadRangeSamples(); consumed
         * samples can therefore not be reused.  The epoch-indexed _alldata
         * stays an insertion-only log (load() above still serves it).
         */
        bool eraseBefore(const std::string& id, const double& t_cut);

        void calRobustScore();

        void printNlosMeasurements() const;

        /** @brief configured anchor ids (in insertion order) */
        const std::vector<std::string>& nodes() const { return _nodes; }

        //virtual bool available(const base_time& t);
        void interpolation_flag(bool flag, double n) {
            iflag = flag;
            noise = n;
        }

        void velocity(Triple v) {
            vel = v;
        }


    private:
        int _node_num;
        hwa_map_ti_uwbnode _alldata;
        hwa_map_it_uwbnode id_alldata;
        hwa_map_it_uwbnode id_alldata_copy;
        bool iflag = false;
        double noise;
        std::vector<std::string> _nodes;
        Triple vel;
        mutable std::mutex _data_mutex;   ///< guards _alldata / id_alldata
    };

}

#endif
