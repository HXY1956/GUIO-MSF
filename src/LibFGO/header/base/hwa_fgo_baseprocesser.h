#ifndef hwa_fgo_base_processer_h
#define hwa_fgo_base_processer_h

#include "hwa_ins_proc.h"
#include "hwa_base_eigendef.h"
#include "hwa_base_allpar.h"
#include "hwa_base_mutex.h" 
#include "hwa_base_time.h"
#include "hwa_base_data.h"
#include "hwa_base_posdata.h"
#include "hwa_base_preintegration.h"
#include "hwa_set_base.h"
#include "hwa_set_ign.h"
#include "hwa_set_fgo.h"
#include <cmath>
#include <cstdint>
#include <limits>

#include "hwa_fgo_factor_imu_preintegration.h"
#include "hwa_fgo_factor_initial_bias.h"
#include "hwa_fgo_factor_initial_pose.h"
#include "hwa_fgo_factor_marginalization.h"
#include "hwa_fgo_factor_pose_local_parameterization.h"

#define DELAY 0.001
#define WINDOW_SIZE 20
#define NUM_OF_F 1000
#define NUM_OF_ARC 10000  //for ambiguity arc 


using namespace hwa_base;
using namespace hwa_set;
using namespace hwa_ins;

namespace hwa_fgo {
    struct MEAS_INFO {
        double tmeas, MeasYaw, MeasVf, MeasHgt;        /// meas time,meas yaw,meas velocity foward,meas height
        Triple MeasVel, MeasPos, MeasAtt;  /// meas velosity and position  & attitude addwh
        Triple _Cov_MeasVn, _Cov_MeasPos, _Cov_MeasAtt;  /// meas velosity and position convariance
        Triple _Cov_MeasNHC, _Cov_MeasZUPT;
        double _Cov_MeasZIHR, _Cov_MeasOdo, _Cov_MeasYaw;
    };

    enum SENSOR_NODE {
        GNSS_NODE,
        UWB_NODE,
        VIS_NODE,
        LIDAR_NODE,
		DEFAULT_NODE
    };

    enum SOLVER_FLAG {
        INITIAL,
        NON_LINEAR
    };

    std::string sensor_node2str(SENSOR_NODE node);

    enum SIZE_PARAMETERIZATION
    {
        SIZE_POSE = 7,
        SIZE_SPEEDBIAS = 9,
        SIZE_FEATURE = 1,
        SIZE_AMB = 1,
        SIZE_CRD = 3,
        SIZE_SPEED = 3
    };


    void saveMatrix(const Matrix& M, const std::string& filename);

    class fgo_info {

    public:
        fgo_info();
        fgo_info(set_base* _set);
        bool time_to_margin();
        enum MARGIN_FLAG {
            MARGIN_OLD = 0,
            MARGIN_SECOND_NEW = 1
        };
        MARGIN_FLAG _margin_flag = MARGIN_OLD;
        int _margin_drop_index = 0;
        bool _get_imu_interval(
            double t0,
            double t1,
            std::vector<std::pair<double, Eigen::Vector3d>>& accVector,
            std::vector<std::pair<double, Eigen::Vector3d>>& gyrVector);

        bool _pre_integration(double t1, double t2);

        void _delete_pre_integration();

        void slide_window();

        void printSlidingWindowStates() const;

    public:
        std::map<SENSOR_NODE, std::vector<int>> _Node_index;
        Eigen::Vector3d        _Ps[(WINDOW_SIZE)];							///< position of frame
        Eigen::Vector3d        _Vs[(WINDOW_SIZE)];							///< velocity of frame
        Eigen::Matrix3d        _Rs[(WINDOW_SIZE)];							///< rotation of frame
        Eigen::Vector3d        _Bas[(WINDOW_SIZE)];						///< bias of acceleration
        Eigen::Vector3d        _Bgs[(WINDOW_SIZE)];
		double  		       _Time[(WINDOW_SIZE)];						///< time of frame
        IntegrationBase* _pre_integrations[(WINDOW_SIZE)] = {};
        std::vector<double> _dt_buf[(WINDOW_SIZE)];
        std::vector<Eigen::Vector3d> _linear_acceleration_buf[(WINDOW_SIZE)];	///< buffer to store linear_acceleration info
        std::vector<Eigen::Vector3d> _angular_velocity_buf[(WINDOW_SIZE)];
        SO3 _leave_R;
        Triple _leave_T;
        Triple _leave_V;
        double _leave_t;
        std::map<base_time, MOTION_TYPE> _map_motion;
        std::map<base_time, std::pair<Eigen::Vector3d, Eigen::Quaterniond>> _map_pose;
        bool new_state_inserted = false;
        double _cur_node_time = -1;
        double _last_pre_integration_time = -1;             ///last pre integration  time
        double cost = 0;

    public:
        std::map<std::uintptr_t, double*> addr_shift;
        MarginalizationInfo* marginalization_info = nullptr;
        MarginalizationInfo* _last_marginalization_info = nullptr;			/// info of last marginalized frame
        std::vector<double*> _last_marginalization_parameter_blocks;	/// block to store info of last marginalized parameters
        /// parameters  blocks for Ceres solver 
        double _para_pose[WINDOW_SIZE][SIZE_POSE];				///< pose 
        double _para_speed_bias[WINDOW_SIZE][SIZE_SPEEDBIAS];	///< speed and bias
        double _para_feature[NUM_OF_F][SIZE_FEATURE];				///< feature inverse depth
        double _para_ex_pose[2][SIZE_POSE];							///< external pose 
        double _para_retrive_pose[SIZE_POSE];						///< unused
        double _para_td[1][1];										///< time delay
        double _para_tr[1][1];										///< unused    

        std::vector<double*> t_array; ///<for global pose graph optimization,the translation variables are stored in it
        std::vector<double*> q_array; ///<for global pose graph optimization,the rotation variables are stored in it
        double _para_CRD[WINDOW_SIZE][SIZE_CRD];                     ///<ECEF coordinate (XYZ) in sliding window
        double _para_SPEED[WINDOW_SIZE][SIZE_SPEED];                 ///<ECEF Velocity (Vx,Vy,Vz) in sliding window
        double _para_amb[NUM_OF_ARC][SIZE_AMB];                    ///carrier-phase ambiguity arc tracked in sliding window 

        bool          _local_window = false;        ///< 1 -> solver state is local ENU
        Triple        _anc_ecef = Triple::Zero();   ///< geodetic anchor [ECEF]
        double        _para_yaw_enu_local[1] = { 0.0 };   ///< 4-DoF block: ENU <- local yaw
        double        _para_anc_ecef[3] = { 0.0, 0.0, 0.0 }; ///< 4-DoF block: anchor [ECEF]
        Eigen::Matrix3d _R_ecef_enu = Eigen::Matrix3d::Identity();  ///< n -> e at the anchor
        Eigen::Matrix3d _R_enu_ecef = Eigen::Matrix3d::Identity();

        void setGlobalAnchor(
            const Triple& p_ecef, const Eigen::Matrix3d& R_n_e);
        Eigen::Matrix3d _localYaw() const;
        Triple _toEcef(const Triple& p_local) const;
        Triple _toLocal(const Triple& p_ecef) const;
        Triple _vecToLocal(const Triple& v_ecef) const;
        Eigen::Matrix3d _rotToLocal(
            const Eigen::Matrix3d& R_ecef_body) const;
        Eigen::Matrix3d _rotToEcef(
            const Eigen::Matrix3d& R_local_body) const;

        Eigen::Vector3d _acc_0, _gyr_0;
        Eigen::Vector3d _acc_0_store, _gyr_0_store;

        std::queue<std::pair<double, Eigen::Vector3d>> _accBuf, _accBuf_store;
        std::queue<std::pair<double, Eigen::Vector3d>> _gyrBuf, _gyrBuf_store;

        std::map<double, std::pair<Eigen::Vector3d, Eigen::Vector3d>> _imu_history;

        int rover_count = 0;
        double _pixel_error = 1.0;				///< error of pixel
        double _laser_cloud_error = 1.0;			///< error of laser cloud
        double _acc_n = 0.05;						///< accelerometer measurement noise
        double _acc_w = 0.001;						///< accelerometer bias random work noise
        double _gyr_n = 0.005;						///< gyroscope measurement noise
        double _gyr_w = 0.0001;						///< gyroscope bias random work noise
        double _relative_pos_var = 0.1;			///< relative position variance
        double _relative_rot_var = 0.001;			///< relative rotation variance		
        int _window_size = 10;
        Eigen::Vector3d _gravity;				///< gravity
        bool _first_imu = false;
		SOLVER_FLAG _solver_flag = INITIAL;
        bool _vins_gauge_enabled = false;      ///< preserve VINS-Mono first-node pose gauge
    };

    class baseprocesser{
    public:
        baseprocesser();
        explicit baseprocesser(const baseprocesser& B);
        explicit baseprocesser(
            const baseprocesser& B, SENSOR_NODE node_type);
        explicit baseprocesser(
            std::shared_ptr<set_base> gset,
            base_log spdlog,
            std::string name,
            base_time _beg = FIRST_TIME,
            base_time _end = LAST_TIME);
        explicit baseprocesser(
            std::shared_ptr<set_base> gset,
            base_log spdlog,
            std::string name,
            SENSOR_NODE node_type,
            base_time _beg = FIRST_TIME,
            base_time _end = LAST_TIME);
        ~baseprocesser();
        double dTime();
        base_time& Time();
        base_time& _beg();
        base_time& _end();
        /// Shared sliding-window/INS state.  Exposed so that the initializer
        /// (which owns its workers rather than inheriting from baseprocesser)
        /// can read the window without duplicating the state.
        fgo_info* info() const;
        virtual int ProcessOneEpoch();
        virtual void AddData(base_data* data);
        virtual void timesynchronization(base_time t);
        virtual bool _time_valid(base_time time);
        virtual MEAS_TYPE _getPOS(
            base_time inst, base_posdata::data_pos& pos, MEAS_INFO& m);
        virtual bool _init();
        virtual bool load_data();
        virtual void _addResidualBlocks(ceres::Problem& problem);
        virtual void _addMarginInfo();
        template <class T1, class T2>
        static void m_out(T1 const& name, T2 const& matrix);
        bool timecheck();
        bool check_same_node();
        Matrix _getPx();
        bool new_node_inserted();
        bool _time_to_margin();
        void reset_status();
        void set_solver_flag(SOLVER_FLAG flag);
        SOLVER_FLAG _get_solver_flag();
        void _set_frame_pose();
        void _delete_frame_pose();

        virtual void _fgo_vector_to_double();
        virtual void _fgo_double_to_vector();
        void _refine_frame_pose(const SO3& _R, const Triple& _t);
        void printSlidingWindowStates() const;
        void motion_insert(base_time time, MOTION_TYPE type);
        virtual void slide_window();
        const std::vector<int>& _node_index_copy();
        std::vector<int>& _node_index();
        SENSOR_NODE _get_node_type();

    protected:
        std::shared_ptr<set_base> _gset;
        std::shared_ptr<ins_obj> _sins;
        std::shared_ptr<ins_scheme> _shm;
        std::shared_ptr<fgo_info> _fgo_info;
        std::string _name;
        SENSOR_NODE _node = DEFAULT_NODE;
        base_time TimeStamp = FIRST_TIME;
        base_time beg = FIRST_TIME;
        base_time end = LAST_TIME;
        base_log _spdlog;
    };
}


#endif
