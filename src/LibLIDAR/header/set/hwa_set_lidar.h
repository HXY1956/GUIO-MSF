#ifndef hwa_set_lidar_h
#define hwa_set_lidar_h

#define XMLKEY_LIDAR "lidar"
#include "hwa_lidar_utility.h"
#include "hwa_lidar_feature.h"
#include "hwa_set_base.h"

using namespace hwa_base;

namespace hwa_set
{
    class set_lidar : public virtual set_base
    {
    public:
        /** @brief constructor. */
        set_lidar();

        /** @brief default constructor. */
        ~set_lidar();

        /** @brief empty function    */
        void check();

        /** @brief empty function    */
        void help();

        double start();
        double end();

        /**
        * @brief get lidardata interval
        * @return double    time interval of lidar data
        */
        double ts();

        /**
        * @brief get imudata interval
        * @return double    time interval of IMU data
        */
        double imu_ts();

        /**
        * @brief get lidardata frequency
        * @return int        frequency of lidar data
        */
        int freq();

        bool build_map();

        /**
        * @brief get imudata frequency
        * @return int        frequency of IMU data
        */
        int imu_freq();

        /**
        * @brief get rotation from lidar to imu
        * @return SO3    rotation from lidar to imu
        */
        SO3 R_lidar_imu();

        /**
        * @brief get translation from lidar to imu
        * @return Triple    translation from lidar to imu
        */
        Triple t_lidar_imu();

        /**
        * @brief get transformation from lidar to imu
        * @return Eigen::Isometry3d    transformation from lidar to imu
        */
        Eigen::Isometry3d T_lidar_imu();
        
        /*Lidar Parameters*/
        /**
        * @brief get number of scans
        * @return int    number of scans
        */
        int n_scans();    

        /**
        * @brief get window size of lidar frame
        * @return int    window size of lidar frame
        */
        int window_size();

        double dt_lidar_imu();

        /**
        * @brief get sharp resolution of map
        * @return double    sharp resolution of map
        */
        double keyframe_trans_thresh();

		double keyframe_rot_thresh();

        double map_resolution_sharp();

        /**
        * @brief get surf resolution of map
        * @return double    surf resolution of map
        */
        double map_resolution_surf();

        /**
        * @brief get prior map resolution
        * @return double    prior map resolution
        */
        double prior_map_resolution();


        /**
        * @brief get status of scan use
        * @return bool        status of scan use
        */
        bool use_scan();

        /**
        * @brief get status of map use
        * @return bool        status of map use
        */
        bool use_map();

        /**
        * @brief get status of plane patch use
        * @return bool        status of plane patch use
        */
        bool use_pp();

        /**
        * @brief get status of segmenter use
        * @return bool        status of point cloud segmenter use
        */
        bool use_segmenter();
        /**
        * @brief get distortion
        * @return bool        distortion        
        */
        bool distortion();

        /**
        * @brief get close threshold
        * @return double         close threshold
        */
        double close_threshold();

        /**
        * @brief get noise of lidar scan observation
        * @return double         noise of lidar scan observation
        */
        double scan_observation_noise();

        /**
        * @brief get noise of lidar map observation
        * @return double         noise of lidar map observation
        */
        double map_observation_noise();
    
        /**
        * @brief whether estimate extrinsic
        * @return bool        status of estimating extrinsic
        */
        bool estimate_extrinsic();

        /**
        * @brief get initial lidar extrinsic rotation covariance
        * @return Triple        initial lidar extrinsic rotation covariance
        */
        Triple initial_lidar_extrinsic_rotation_cov();

        /**
        * @brief get initial lidar extrinsic rotation covariacne
        * @return Triple        initial lidar extrinsic rotation covariacne
        */
        Triple initial_lidar_extrinsic_translation_cov();

        int num_particles();
        double barrior();
        double kappa_sig();
        double alpha_sig();
        double E0();
        double G0();
        int dof1();
        int dof2();
        int max_iter();
        double Tau();
        double proc_noise();
        double max_res_norm();
        std::string filter();
        std::string proc_mode();

        /* ---------- FGO lidar: scan type & feature extraction ---------- */
        /**
        * @brief scan type of the lidar
        * @return LIDAR_SCAN_TYPE    velodyne (ring based) / livox (solid state)
        */
        hwa_lidar::LIDAR_SCAN_TYPE scan_type();

        /** @brief kept edge (corner) features per sweep */
        int max_edge();

        /** @brief kept plane (surf) features per sweep */
        int max_plane();

        /** @brief k-NN neighbourhood size used by the Livox extractor */
        int feature_knn();

        /** @brief voxel leaf used to spread the Livox features [m] */
        double feature_voxel_leaf();

        /** @brief Velodyne/Ouster horizontal resolution of the range image */
        int range_image_cols();

        /** @brief whether the intensity column carries the point sweep time */
        bool intensity_is_time();

        /** @brief number of local-map keyframes kept for data association */
        int map_keyframe_size();

        /** @brief Ceres wall-clock limit per solve [s] */
        double lidar_solver_time_limit();

        /** @brief search radius for the plane / line fit [m] */
        double map_search_radius();

        /** @brief enable rigid lidar measurement factors in the FGO */
        bool use_lidar_factor();

        /**
        * @brief verbose debug output of the FGO lidar path
        * @return bool        true  -> print the per-evaluate dump of the lidar
        *                             factors and the per-epoch / per-keyframe
        *                             diagnostics of the lidar processor
        *                     false -> stay quiet (default, much faster)
        */
        bool lidar_debug();

        /** @brief diagnostic level: 0 quiet, 1 summary, 2 factors, 3 features */
        int lidar_debug_level();

        /* ---------- FGO lidar: global mapping ---------- */
        /** @brief output path of the merged global point cloud */
        std::string global_map_output();

        /** @brief voxel leaf applied when storing a keyframe cloud [m] */
        double global_map_store_leaf();

        /** @brief voxel leaf applied when writing the global cloud [m] */
        double global_map_leaf();

        /** @brief colour mode: height; intensity; normal; sequence */
        std::string global_map_color();

        /** @brief output frame of the saved map: ecef (default) or enu (z-up) */
        std::string global_map_frame();

        /** @brief point set of the saved map: all (default) or features */
        std::string global_map_points();

        /** @brief cell size of the ground grid used by the height colour [m] */
        double global_map_ground_cell();

        /** @brief take every N-th map keyframe for the GLFW cloud preview */
        int map_display_period();

        /** @brief max wait [s] for the pose window before a sweep is deskewed anyway */
        double lidar_deskew_max_wait();


        /** @brief processing rate limit of the lidar sweeps [Hz]; <=0 -> all */
        double lidar_proc_freq();

        /** @brief range gate of the mapping points [m] */
        double global_map_max_range();

        /** @brief size_t cap on the map points (0 -> default) */
        double global_map_max_points();


    protected:

        double _e0;
        double _g0;
        double _max_res_norm;
        double _barrior;
        double _kappa_sig;
        double _alpha_sig;
        int _dof1;
        int _dof2;
        double _tau;
        double _proc_noise;
        int _max_iter;
        int _num_particles;
    };
}
#endif
