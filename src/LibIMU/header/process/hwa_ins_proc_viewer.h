#ifndef hwa_ins_proc_viewer_h
#define hwa_ins_proc_viewer_h
#include <Eigen/Core>
#include <GLFW/glfw3.h>
#include <vector>
#include <utility>
#include <thread>
#include <mutex>
#include <math.h>
#include <map>

typedef std::vector<std::pair<SO3, Triple>> Frames;
typedef std::vector<Triple> VPointCloud;
typedef std::vector<Triple> Trajectory;

namespace hwa_ins
{
    class ins_viewer
    {
    public:
        ins_viewer();
        ~ins_viewer();
    public:
        void Show();
        void ClearView();
        void SetFrames(const Frames &t);
        void SetFrames(const std::vector<Frames> &vt);
        void AddNewFrame(const std::pair<SO3, Triple> &f);

        void SetPointCloud(const VPointCloud &pc);
        void SetPointCloud(const std::vector<VPointCloud> &vpc);
        // Incremental lidar global-map preview: decimated map keyframe clouds
        // already expressed in the viewer's local display frame (ENU, z up).
        // The viewer colours them by height; hiding only skips the drawing.
        void AddLidarMapCloud(const VPointCloud &points);
        void ClearLidarMap();
        // Incremental visual 3D feature-point map (the landmarks the VINS
        // front end triangulated and the last nonlinear optimization declared
        // valid, i.e. solver_flag == 1).  Every point carries the id of the
        // feature it comes from: an id that arrives again MOVES its existing
        // point instead of appending a duplicate, so the caller can simply
        // re-send the whole set once the pose graph corrected the historical
        // landmarks.  A feature that slides out of the estimator window is NOT
        // removed here - only ClearVisualFeatureMap() empties this map.
        void UpdateVisualFeatureMap(const std::vector<std::pair<double, Eigen::Vector3d>> &points);
        void ClearVisualFeatureMap();
        void SetPlaneCloud(const std::vector<Triple> &_pcs, const std::vector<std::vector<Triple>> & _near_points);
        void AddNewPoint(const Triple &p);
        void AddNewPoint(const std::vector<Triple> &p);

        void SetTrajectory(const Trajectory &t);
        void SetTrajectory(const std::vector<Trajectory> &vt);
        void AddNewPos(const Triple &p);
        // Pose-graph optimized trajectory + loop-closure pairs. The path is
        // REPLACED (not appended) on every call, so after optimizeGraph moves
        // historical keyframes the whole drawn path is rebuilt. loop edges are
        // indices into the pose-graph trajectory list and are redrawn from the
        // current positions on every frame.
        void SetPoseGraphPath(const Trajectory &t,
                              const std::vector<std::pair<int, int>> &loop_edges);
        void Hide();
    private:
        void Run();

    private:
        static std::vector<ins_viewer*> vptr;
        GLFWwindow* window;
        std::thread *t;
        std::mutex m_mutex;
        std::vector<Trajectory> mv_trajectory;
        Trajectory mv_pg_trajectory;                    // optimized pose-graph path
        std::vector<std::pair<int, int>> mv_loop_edges; // loop pairs (indices)
        std::vector<VPointCloud> mv_pointCloud;
        // Incremental lidar map preview, kept in vertex-array form (GL_FLOAT xyz
        // + GL_UNSIGNED_BYTE rgb): it grows to hundreds of thousands of points,
        // which immediate-mode drawing cannot serve at interactive rates.
        std::vector<float> mv_lidar_map_xyz;            // x,y,z triplets
        std::vector<unsigned char> mv_lidar_map_rgb;    // r,g,b triplets
        // Visual feature map, same client-side vertex-array layout as the lidar
        // preview.  mv_vis_feat_slot maps a feature id to its point index so a
        // repeated update overwrites the point in place (no duplicates).
        std::vector<float> mv_vis_feat_xyz;             // x,y,z triplets
        std::vector<unsigned char> mv_vis_feat_rgb;     // r,g,b triplets
        std::map<double, size_t> mv_vis_feat_slot;      // feature id -> point index
        std::vector<Triple> pcs;
        std::vector<std::vector<Triple>> near_points;
        std::vector<Frames> mv_frames;
    };
}
#endif
