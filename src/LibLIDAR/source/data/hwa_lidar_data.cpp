#include "hwa_lidar_data.h"

using namespace std;

hwa_lidar::lidar_data::lidar_data() :base_data()
{
    id_type(ID_TYPE::LIDARDATA);
}

int hwa_lidar::lidar_data::add_LIDAR(const double& t, const string& lidar_path)
{
#ifdef BMUTEX   
    boost::mutex::scoped_lock lock(_mutex);
#endif
    

    lidarPath tmp = { t,lidar_path};
    _veclidar.push_back(tmp);

    
    return 0;
}


bool hwa_lidar::lidar_data::load(const double& imu_t, double& lidar_t,
                                 lidarPath& lidar_path, double dt)
{
    // Same scheme as hwa_vis::vis_data::load(): a LiDAR stamp 't' corresponds to
    // the IMU epoch 't + dt', so the frame is matched against (imu_t - dt) and
    // returned with the offset applied.  Frame selection, batching, deskew and
    // dTime() therefore all run on the IMU time base.
    const double imu_t_adjusted = imu_t - dt;

    for (int i = 0; i < _veclidar.size(); i++)
    {
        if (fabs(_veclidar.at(i).t - imu_t_adjusted) <= 0.005)
        {
            lidar_t = _veclidar.at(i).t + dt;
            lidar_path = _veclidar.at(i);
            _veclidar.erase(_veclidar.begin(), _veclidar.begin() + i + 1);
            return true;
        }
        if (_veclidar.at(i).t - imu_t_adjusted > 0.005) return false;
    }

    // Nothing matched: report it instead of returning success with a stale path
    // and a zeroed timestamp (the previous behaviour silently dropped frames).
    return false;
}

int hwa_lidar::lidar_data::size()
{
    return _veclidar.size();
}


