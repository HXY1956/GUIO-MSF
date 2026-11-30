#ifndef HWA_FGO_LIDAR_DEBUG_H
#define HWA_FGO_LIDAR_DEBUG_H

namespace hwa_fgo
{
    /// Runtime switch for verbose LiDAR diagnostics, set by <lidar><lidar_debug>.
    inline bool& lidar_debug_enabled()
    {
        static bool enabled = false;
        return enabled;
    }
}

#endif
