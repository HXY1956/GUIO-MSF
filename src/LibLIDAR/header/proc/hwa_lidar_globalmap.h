#ifndef hwa_lidar_globalmap_h
#define hwa_lidar_globalmap_h

#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "hwa_lidar_utility.h"

namespace hwa_lidar
{
    /// How the global map colours its points.
    ///
    ///   HEIGHT    : rainbow over the height above the local ground.  Cheap,
    ///               but ground and walls of similar height share a colour.
    ///   INTENSITY : rainbow over the (robustly normalized) return intensity.
    ///   NORMAL    : rainbow over the local surface inclination.  Horizontal
    ///               surfaces (ground, roofs) take one end of the scale and
    ///               vertical surfaces (walls, facades) the other, which is
    ///               what makes object outlines pop out.  This is the default.
    ///   SEQUENCE  : rainbow over the keyframe index (shows the trajectory).
    ///   NONE      : NO colouring at all.  The cloud is written as XYZI, i.e.
    ///               geometry plus the return intensity, and the colour scale
    ///               is left to the viewer (e.g. CloudCompare "Scalar field").
    ///               This is what the LIO-SAM exporter does (XYZI PCD).
    enum MAP_COLOR_MODE
    {
        MAP_COLOR_HEIGHT = 0,
        MAP_COLOR_INTENSITY,
        MAP_COLOR_NORMAL,
        MAP_COLOR_SEQUENCE,
        MAP_COLOR_NONE
    };

    MAP_COLOR_MODE str2mapcolor(const std::string& s);
    std::string mapcolor2str(MAP_COLOR_MODE m);

    /// "<global_map_frame>": "ecef" (default, anchored ECEF axes) or "enu"
    /// (local east/north/up at the same anchor, i.e. the z-up frame of
    /// LIO-SAM's GlobalMap.pcd).
    bool str2mapframe_enu(const std::string& s);

    /// Pose pair of a reference (pose graph) keyframe: the raw VIO pose and the
    /// pose after the 4DoF pose-graph correction.  The implied correction is
    ///     dR = R_corrected * R_raw^T ,  dt = t_corrected - dR * t_raw
    /// and is applied to every map keyframe belonging to that epoch.
    struct map_kf_pose
    {
        double time = 0.0;
        SO3 R = SO3::Identity();
        Triple t = Triple::Zero();
        SO3 R_raw = SO3::Identity();
        Triple t_raw = Triple::Zero();
    };

    struct lidar_global_map_config
    {
        double store_leaf = 0.15;      ///< voxel leaf applied before storing [m]
        double output_leaf = 0.10;     ///< voxel leaf applied when saving [m]
        double min_range = 0.5;        ///< drop points closer than this [m]
        double max_range = 80.0;       ///< drop points farther than this [m]

        /// Frame the saved cloud is expressed in:
        ///   false (default) - local frame with ECEF axes, translated by the
        ///                     anchor of the first map keyframe
        ///                     (ECEF = pcd_point + anchor, as the PCD header
        ///                     says).  This is the historical output.
        ///   true            - local ENU at that same anchor: X = east,
        ///                     Y = north, Z = UP.  This is the frame LIO-SAM's
        ///                     GlobalMap.pcd lives in (z-up), and it is what
        ///                     makes "colour by height" work in CloudCompare.
        /// Setting `<lidar><global_map_frame>enu</global_map_frame>` selects it.
        bool output_enu = false;

        /// Cell size [m] of the coarse ground grid used by the HEIGHT colour.
        /// Each cell keeps a low percentile of the local UP coordinate, so a
        /// point is coloured by its height above the ground *under it* instead
        /// of above one plane fitted through the whole map.  <= 0 falls back to
        /// a single global cell (the old behaviour).
        double ground_cell = 20.0;

        double height_min = -2.0;      ///< height colour range, above the ground
        double height_max = 15.0;
        double intensity_lo = 0.0;     ///< intensity colour range; hi == 0 means
        double intensity_hi = 0.0;     ///< "derive from percentiles"

        int   normal_knn = 8;          ///< neighbourhood for NORMAL colouring
        MAP_COLOR_MODE color_mode = MAP_COLOR_NORMAL;

        /// Soft cap on the retained points; once exceeded, the oldest keyframes
        /// stop being stored and a warning is printed once.
        size_t max_stored_points = 40000000;
    };

    /**
     * @brief Global point cloud assembled from the lidar keyframes.
     *
     * A map keyframe stores its cloud in the lidar frame of its own epoch plus
     * the world (ECEF) pose of that epoch, and the merged cloud is produced on
     * demand as  union_i  T_i * cloud_i .
     *
     * Two consequences matter here:
     *   - "merging on slide-out" is a storage step, so nothing is destroyed and
     *     a keyframe can be re-merged as often as needed;
     *   - when the pose graph corrects the trajectory only the poses change and
     *     the same local clouds are re-merged, so the geometry that was already
     *     accumulated follows the corrected poses automatically.  Baking points
     *     into a single world cloud at insertion time (what the MSF mapping
     *     thread does) cannot do that.
     */
    class lidar_global_map
    {
    public:
        lidar_global_map() {}
        ~lidar_global_map() {}

        void setConfig(const lidar_global_map_config& c) { cfg_ = c; }
        const lidar_global_map_config& config() const { return cfg_; }

        void reset();

        /**
         * @brief Store one map keyframe.
         * @param[in] time       epoch of the cloud (vision keyframe time)
         * @param[in] R_wl,t_wl  lidar -> ECEF pose of that epoch (raw VIO)
         * @param[in] cloud      cloud in the lidar frame of that epoch
         * @param[in] dR,dt      4DoF correction valid at that epoch:
         *                       R = dR*R_wl, t = dR*t_wl + dt (identity when
         *                       the epoch has no pose-graph correction yet).
         *                       The raw pose is still stored, so a later
         *                       re-optimization can re-derive the corrected
         *                       pose from it.
         * @return false when the cloud is empty or the point budget is used up
         */
        bool addKeyframe(double time, const SO3& R_wl, const Triple& t_wl,
                         const CloudPtr& cloud,
                         const SO3& dR = SO3::Identity(),
                         const Triple& dt = Triple::Zero());

        /**
         * @brief Re-derive every keyframe pose from the pose graph.
         * @param[in] pg_kfs    raw / corrected pose pairs exported by the PG
         * @param[in] time_tol  preferred max |dt| for matching a map kf to a
         *                      PG kf; the nearest PG kf is used when none
         *                      falls within this tolerance
         * @return number of keyframes whose pose actually changed
         */
        size_t updateCorrections(
            const std::vector<map_kf_pose>& pg_kfs,
            double time_tol = std::numeric_limits<double>::max());

        /**
         * @brief ECEF cloud of one stored keyframe (corrected pose).
         *
         * Used by the incremental GLFW preview, which takes every N-th map
         * keyframe instead of the whole (too dense) map.  No colouring is done
         * here: the viewer owns the display frame and colours by height.
         */
        bool keyframeCloudEcef(size_t index, std::vector<Triple>& out) const;

        /// Merged and coloured global cloud using the current poses.
        CloudRGBPtr buildGlobalCloud(bool downsample = false) const;

        /**
         * @brief Merged global cloud WITHOUT any colouring.
         *
         * Same keyframes, same anchor offset and same hand-written voxel merge
         * as buildGlobalCloud(), but the points come back as XYZI: geometry
         * plus the return intensity, with no rainbow applied.  Used by the
         * MAP_COLOR_NONE export so that the colour scale is chosen by the
         * viewer instead (CloudCompare scalar field) - the way LIO-SAM writes
         * its GlobalMap.pcd.
         *
         * @param[in] downsample  voxel-merge at max(output_leaf, store_leaf)
         */
        CloudPtr buildGlobalCloudRaw(bool downsample = false) const;

        /**
         * @brief Merge, downsample and write the cloud to 'path'.
         * The parent directory is created when missing.
         *
         * MAP_COLOR_NONE writes an XYZI cloud (no rgb field at all), every
         * other colour mode writes the rainbow-coloured XYZRGB cloud.
         */
        bool saveToFile(const std::string& path, bool downsample = true) const;

        size_t keyframeCount() const { return _kfs.size(); }
        size_t storedPointCount() const;
        bool   corrected() const { return _corrected; }

    private:
        struct KeyFrame
        {
            double time = 0.0;
            SO3 R_raw = SO3::Identity();      ///< lidar pose at insertion (VIO)
            Triple t_raw = Triple::Zero();
            SO3 R = SO3::Identity();          ///< current (corrected) pose
            Triple t = Triple::Zero();
            CloudPtr cloud;                   ///< lidar frame of its own epoch
            std::vector<Eigen::Vector3f> normal;   ///< lidar frame (NORMAL mode)
        };

        /// Coarse 2D ground grid in the local ENU plane: cell key -> ground UP.
        using ground_map_t = std::unordered_map<long long, float>;

        void _computeNormals(KeyFrame& kf) const;
        void _colorize(const KeyFrame& kf, size_t kf_index,
                       const Eigen::Matrix3d& C_e_enu, const Eigen::Vector3d& p0,
                       const ground_map_t& ground, double ground_cell,
                       double ground_fallback, double ilo, double ihi,
                       CloudRGBPtr& out) const;

        std::vector<KeyFrame> _kfs;
        lidar_global_map_config cfg_;
        bool _corrected = false;
        bool _budget_warned = false;
        size_t _stored_points = 0;

        /// Local-frame anchor: the ECEF position of the first stored keyframe.
        ///
        /// Clouds handed out for writing are expressed relative to it.  ECEF
        /// coordinates are ~6.4e6 m, where a float32 only resolves 0.5 m
        /// (coarser than the 0.15 m voxel leaf); storing the offset keeps the
        /// resolution at ~1e-5 m.  The anchor is written into the PCD header,
        /// so ECEF = file_point + anchor stays recoverable.
        Eigen::Vector3d _anchor = Eigen::Vector3d::Zero();
        bool _anchor_set = false;
    };

}  // namespace hwa_lidar

#endif
