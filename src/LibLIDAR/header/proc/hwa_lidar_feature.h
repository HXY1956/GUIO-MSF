#ifndef hwa_lidar_feature_h
#define hwa_lidar_feature_h

#include <functional>
#include <string>
#include <vector>

#include "hwa_lidar_utility.h"

namespace hwa_lidar
{
    // ================================================================
    // Scan types
    //
    // VELODYNE : mechanically spinning, the points naturally form rings.
    //            Feature selection follows the LOAM sweep: per-ring
    //            curvature, sharp / flat split, and the point time comes
    //            from the azimuth sweep angle.
    // LIVOX    : solid state / non-repetitive scan pattern, no rings.
    //            Feature selection uses a k-NN curvature instead and the
    //            point time comes from the point order inside the sweep
    //            (or from the intensity column when the driver encodes it).
    // ================================================================
    enum LIDAR_SCAN_TYPE
    {
        LIDAR_VELODYNE = 0,
        LIDAR_LIVOX
    };

    LIDAR_SCAN_TYPE str2lidartype(const std::string& s);
    std::string lidartype2str(LIDAR_SCAN_TYPE t);

    /// A feature point straight out of the raw sweep.
    struct lidar_feature_point
    {
        Triple p = Triple::Zero();   ///< point in the lidar frame
        double t_rel = 0.0;          ///< offset from the sweep start [s]
        int    ring = 0;             ///< ring id (Velodyne) / 0 (Livox)
    };

    /// Edge (corner) and plane (surf) features of one sweep.
    struct lidar_feature_set
    {
        std::vector<lidar_feature_point> edge;    ///< sharp / corner
        std::vector<lidar_feature_point> plane;   ///< flat / planar
        /// The filtered sweep itself (lidar frame) plus each point's sweep
        /// offset.  The mapping stage motion-compensates this cloud so that
        /// the whole scan - not just the selected features - can be merged
        /// into the global map.
        CloudPtr cloud;
        std::vector<double> t_rel;                ///< per point offset of cloud
        double t_beg = 0.0;                       ///< sweep start (sow+dsec)
        double t_end = 0.0;                       ///< sweep end   (sow+dsec)

        void clear()
        {
            edge.clear();
            plane.clear();
            cloud.reset();
            t_rel.clear();
            t_beg = t_end = 0.0;
        }
    };

    /// Tuning shared by both extractors.
    struct lidar_feature_config
    {
        int    n_scans = 16;             ///< Velodyne ring count
        double scan_period = 0.1;        ///< sweep duration [s]
        double close_threshold = 0.3;    ///< drop points closer than this [m]
        int    max_edge = 150;           ///< kept edge features per sweep
        int    max_plane = 400;          ///< kept plane features per sweep
        int    k_neighbors = 10;         ///< Livox neighbourhood size
        double curvature_ratio = 0.2;    ///< Livox edge fraction of the cloud
        double voxel_leaf = 0.2;         ///< Livox spatial uniformisation [m]
        double max_edge_distance = 50.0; ///< range gate [m]
        bool   intensity_is_time = false;///< intensity column carries t_rel
    };

    /**
     * @brief Interface of a sweep feature extractor.
     *
     * Implementations fill 'out' with edge / plane features expressed in the
     * lidar frame, together with each point's relative sweep time so that the
     * motion compensation stage can deskew it.
     */
    class lidar_feature_extractor
    {
    public:
        explicit lidar_feature_extractor(const lidar_feature_config& cfg) : cfg_(cfg) {}
        virtual ~lidar_feature_extractor() {}

        /**
         * @param[in] t_rel_in  optional per-point time of the *input* cloud in
         *                      seconds relative to the sweep start.  Empty when
         *                      the dataset carries no usable time column, in
         *                      which case the extractor estimates it from the
         *                      sweep geometry.
         */
        virtual bool extract(const CloudPtr& in, double t_beg, lidar_feature_set& out,
                             const std::vector<double>* t_rel_in = nullptr) = 0;

    protected:
        lidar_feature_config cfg_;
    };

    /// LOAM style ring based extractor (Velodyne HDL-16/32/64).
    class lidar_feature_velodyne : public lidar_feature_extractor
    {
    public:
        explicit lidar_feature_velodyne(const lidar_feature_config& cfg)
            : lidar_feature_extractor(cfg) {}
        bool extract(const CloudPtr& in, double t_beg, lidar_feature_set& out,
                     const std::vector<double>* t_rel_in = nullptr) override;
    };

    /// Non-repetitive solid state extractor (Livox Mid-40 / Horizon ...).
    class lidar_feature_livox : public lidar_feature_extractor
    {
    public:
        explicit lidar_feature_livox(const lidar_feature_config& cfg)
            : lidar_feature_extractor(cfg) {}
        bool extract(const CloudPtr& in, double t_beg, lidar_feature_set& out,
                     const std::vector<double>* t_rel_in = nullptr) override;
    };

    /// Factory used by the FGO / MSF processors.
    lidar_feature_extractor* create_lidar_feature_extractor(
        LIDAR_SCAN_TYPE type, const lidar_feature_config& cfg);

    /**
     * @brief Body pose at an arbitrary time inside / around the sweep.
     * @param[in]  t      query time (sow + dsec)
     * @param[out] R_e_b  body -> ECEF rotation
     * @param[out] t_e_b  body position in ECEF
     * @return true when a pose could be produced for that time
     */
    using lidar_pose_lookup =
        std::function<bool(double t, SO3& R_e_b, Triple& t_e_b)>;

    /**
     * @brief Motion compensation (deskew).
     *
     * Every feature point was measured at its own time t_i while the sensor
     * was moving.  Using the body poses supplied by 'lookup' the point is
     * brought back to the common reference epoch t_ref and returned in the
     * lidar frame of that epoch:
     *
     *   p_body(t_i) = R_bl * p_lidar(t_i) + t_bl
     *   p_ecef      = R_eb(t_i) * p_body(t_i) + t_e_b(t_i)
     *   p_body(t_r) = R_eb(t_r)^T * (p_ecef - t_e_b(t_r))
     *   p_lidar(t_r)= R_bl^T * (p_body(t_r) - t_bl)
     *
     * The measurement time of a point is (sweep start + its sweep offset),
     * NOT (reference epoch + its offset): t_ref only selects the frame the
     * result is expressed in.
     *
     * Points whose pose cannot be resolved are dropped.
     *
     * @param[in]  in       raw features (in.t_beg must hold the sweep start)
     * @param[in]  t_ref    reference epoch (the attached keyframe node time);
     *                      this is only the frame the result is expressed in,
     *                      the point times are measured from in.t_beg
     * @param[in]  lookup   body pose provider
     * @param[in]  R_bl     body <- lidar rotation (R_lidar_imu^T)
     * @param[in]  t_bl     lidar origin expressed in the body frame
     * @param[out] out      compensated features (same frame, t_ref)
     */
    bool lidar_deskew(const lidar_feature_set& in,
                      double t_ref,
                      const lidar_pose_lookup& lookup,
                      const SO3& R_bl,
                      const Triple& t_bl,
                      lidar_feature_set& out);

    /**
     * @brief Motion compensation of a whole sweep (mapping path).
     *
     * Same math as lidar_deskew() but applied to every point of a cloud that
     * carries its own sweep offset.  The returned cloud is expressed in the
     * lidar frame of the reference epoch, so it can be handed to the global
     * map together with the reference pose.
     */
    bool lidar_deskew_cloud(const CloudPtr& in,
                            const std::vector<double>& t_rel,
                            double t_sweep,
                            double t_ref,
                            const lidar_pose_lookup& lookup,
                            const SO3& R_bl,
                            const Triple& t_bl,
                            CloudPtr& out);

}  // namespace hwa_lidar

#endif
