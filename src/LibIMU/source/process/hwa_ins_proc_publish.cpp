#include "hwa_ins_proc_publish.h"

hwa_ins::ins_publish::ins_publish()
{
}

hwa_ins::ins_publish::~ins_publish()
{
    if (viewer != nullptr) delete viewer;
}

void hwa_ins::ins_publish::Initialize()
{
    
    viewer = new ins_viewer();
    viewer->Show();
}

void hwa_ins::ins_publish::UpdateNewState(const ImuState& imu_state)
{
    if (viewer != nullptr)
    {
        if (firstFlag_imu)
        {
            if (imu_state.position.norm() >= 0.0)
            {
                _init_imupos = imu_state.position;
                Triple BLH = Cart2Geod(_init_imupos, false);
                R_e_n = hwa_base::Cen(BLH).transpose();
                firstFlag_imu = false;
            }
        }
        _flushPendingLidarMap();
        _flushPendingVisualFeatureMap();
        viewer->SetFrames(std::vector<std::pair<SO3, Triple>>(0));
        std::vector<std::pair<SO3, Triple>> frames;
        Triple Position;
        SO3 atti;

        Position = R_e_n * (imu_state.position - _init_imupos);
        atti = R_e_n * imu_state.orientation.toRotationMatrix();   // body->ENU (display frame)
        frames.push_back(std::make_pair(atti, Position));

        //att
        viewer->SetFrames(frames);
        //trajectory
        viewer->AddNewPos(Position);
    }
}

# if (defined USE_vis) || (defined USE_LIDAR)
void hwa_ins::ins_publish::UpdateNewState(const ImuState &imu_state, const CamStateServer &cam_states, const Triple & init_campos)
{
    if (viewer != nullptr)
    {
        if (firstFlag_imu)
        {
            if (imu_state.position.norm() >= 0.0)
            {
                _init_imupos = imu_state.position;
                Triple BLH = Cart2Geod(_init_imupos, false);
                R_e_n = hwa_base::Cen(BLH).transpose();
                _init_campos = init_campos;
                firstFlag_imu = false;
            }
        }
        if (firstFlag_cam && init_campos.norm() > 0 && cam_states.size() > 0)
        {
            firstFlag_cam = false;
            _init_campos = init_campos;
        }

        _flushPendingVisualFeatureMap();
        viewer->SetFrames(std::vector<std::pair<SO3, Triple>>(0));
        std::vector<std::pair<SO3, Triple>> frames;
        Triple Position;
        SO3 atti;

        Position = R_e_n * (imu_state.position - _init_imupos);
        atti = R_e_n * imu_state.orientation.toRotationMatrix();   // body->ENU (display frame)
        frames.push_back(std::make_pair(atti, Position));
        if (cam_states.size() > 0)
        {
            for (auto & cam_state : cam_states)
            {
                Triple pos_cam;
                SO3 att_cam;
                pos_cam = R_e_n * (cam_state.second.position + _init_campos - _init_imupos);
                att_cam = R_e_n * cam_state.second.orientation.toRotationMatrix();
                frames.push_back(std::make_pair(att_cam, pos_cam));
            }

        }

        //att
        viewer->SetFrames(frames);
        //trajectory
        viewer->AddNewPos(Position);
    }

}


void hwa_ins::ins_publish::UpdateNewState(const ImuState &imu_state, const LidarStateServer &lidar_states, std::vector<Triple> lidarPointcloud)
{
    if (viewer != nullptr)
    {
        if (firstFlag_imu)
        {
            if (imu_state.position.norm() >= 0.0)
            {
                _init_imupos = imu_state.position;
                Triple BLH = Cart2Geod(_init_imupos, false);
                R_e_n = hwa_base::Cen(BLH).transpose();
                firstFlag_imu = false;
            }
        }

        viewer->SetFrames(std::vector<std::pair<SO3, Triple>>(0));
        std::vector<std::pair<SO3, Triple>> frames;
        Triple Position;
        SO3 atti;
        VPointCloud lpc;

        Position = R_e_n * (imu_state.position - _init_imupos);
        atti = R_e_n * imu_state.orientation.toRotationMatrix();   // body->ENU (display frame)
        frames.push_back(std::make_pair(atti, Position));
        if (lidar_states.size() > 0)
        {
            for (auto & lidar_state : lidar_states)
            {
                Triple pos_lidar;
                SO3 att_lidar;
                pos_lidar = R_e_n * (lidar_state.second.position - _init_imupos);
                att_lidar = R_e_n * lidar_state.second.orientation.toRotationMatrix();
                frames.push_back(std::make_pair(att_lidar, pos_lidar));
            }

        }

        for (auto & pt : lidarPointcloud)
        {
            pt = R_e_n * (pt - _init_imupos);
        }

        //att    
        viewer->SetFrames(frames);

        //trajectory
        viewer->AddNewPos(Position);

        //pointcloud
        viewer->SetPointCloud(lidarPointcloud);

        //Triple att = imu_state.orientation.toRotationMatrix().eulerAngles(0, 1, 2);
        //outputFile << std::setw(20) << std::setprecision(nq) << imu_state.time << ","
        //    << std::setw(nq) << std::setprecision(10) << imu_state.position(0) << ","
        //    << std::setw(nq) << std::setprecision(10) << imu_state.position(1) << ","
        //    << std::setw(nq) << std::setprecision(10) << imu_state.position(2) << ","
        //    << std::setw(nq) << std::setprecision(6) << imu_state.orientation.x() << " ,"
        //    << std::setw(nq) << std::setprecision(6) << imu_state.orientation.y() << " ,"
        //    << std::setw(nq) << std::setprecision(6) << imu_state.orientation.z() << " ,"
        //    << std::setw(nq) << std::setprecision(6) << imu_state.orientation.w() << " ,"
        //    << std::setw(nq) << std::setprecision(8) << att(0)*180.0 / M_PI << ","
        //    << std::setw(nq) << std::setprecision(8) << att(1)*180.0 / M_PI << " ,"
        //    << std::setw(nq) << std::setprecision(8) << att(2)*180.0 / M_PI << std::endl;
    }

}

void hwa_ins::ins_publish::UpdateMapPoints(const std::map<FeatureIDType, Triple> & map_points)
{
    if (viewer != nullptr)
    {
        std::vector<Triple> map_points_e;
        for (const auto& pt : map_points)
        {
            map_points_e.push_back(R_e_n*pt.second);
        }
        viewer->SetPointCloud(map_points_e);
    }
}

void hwa_ins::ins_publish::UpdateMapPoints(const std::vector<std::map<FeatureIDType, Triple>>& map_points)
{
    if (viewer != nullptr)
    {
        std::vector<std::vector<Triple>> all_map_points_e;

        for (int i = 0; i < map_points.size(); i++)
        {
            std::vector<Triple> map_points_e;
            for (const auto& pt : map_points[i])
            {
                map_points_e.push_back(R_e_n*pt.second);
            }
            all_map_points_e.push_back(map_points_e);
        }
        viewer->SetPointCloud(all_map_points_e);
    }

}
#endif

void hwa_ins::ins_publish::AddMapPoints(const std::vector<Triple> & map_points)
{
    std::vector<Triple> map_points_e;
    for (const auto& pt : map_points)
    {
        map_points_e.push_back(R_e_n*pt);
    }
    viewer->AddNewPoint(map_points_e);
}


void hwa_ins::ins_publish::UpdateVisualPoints(const std::vector<Triple> & map_points)
{
    if (viewer != nullptr)
    {
        std::vector<Triple> visual_points;
        for (auto point : map_points)
        {
            Triple vis_point = R_e_n * (point + _init_campos - _init_imupos);
            visual_points.push_back(vis_point);
        }
        //pos_cam = R_e_n * (cam_state.second.position + _init_campos - _init_imupos);
        viewer->SetPointCloud(visual_points);
    }
}

void hwa_ins::ins_publish::UpdatePlanePoints(const std::vector<Triple> & pcs, const std::vector<std::vector<Triple>> &_near_points, SO3 R_l_e, Triple t_l_e)
{
    if (viewer != nullptr)
    {
        std::vector<std::vector<Triple>> surroundings;
        std::vector<Triple> centers;
        for (int i = 0; i < pcs.size(); i++)
        {
            std::vector<Triple> one;
            centers.push_back(R_e_n*(R_l_e*pcs.at(i) + t_l_e - _init_imupos));
            for (int j = 0; j < _near_points.at(i).size(); j++)
            {
                one.push_back(R_e_n * (R_l_e*_near_points.at(i).at(j) + t_l_e - _init_imupos));
            }
            surroundings.push_back(one);
        }
        
        viewer->SetPlaneCloud(centers, surroundings);
    }

}

void hwa_ins::ins_publish::UpdatePoseGraphPath(const std::vector<Triple> &ecef_positions,
                                               const std::vector<std::pair<int, int>> &loop_pairs)
{
    if (viewer == nullptr) return;

    // The pose-graph keyframe positions are ECEF; convert them into the same
    // local (ENU) frame as the G-VIO trajectory for a side-by-side display.
    // If the local-frame origin is not initialized yet there is nothing to do.
    if (firstFlag_imu) return;

    Trajectory path;
    path.reserve(ecef_positions.size());
    for (const auto &p : ecef_positions)
    {
        path.push_back(R_e_n * (p - _init_imupos));
    }

    viewer->SetPoseGraphPath(path, loop_pairs);
}

void hwa_ins::ins_publish::UpdateLidarMapCloud(const std::vector<Triple> &ecef_points)
{
    if (viewer == nullptr || ecef_points.empty())
        return;

    // The viewer works in the local ENU frame anchored at the first IMU
    // position; ECEF points are far too large for the (single precision)
    // fixed-function pipeline, so they are rotated into that frame here.
    if (firstFlag_imu)
    {
        _pending_lidar_map.insert(_pending_lidar_map.end(),
                                  ecef_points.begin(), ecef_points.end());
        return;
    }

    VPointCloud local;
    local.reserve(ecef_points.size());
    for (const auto &p : ecef_points)
        local.push_back(R_e_n * (p - _init_imupos));
    viewer->AddLidarMapCloud(local);
}

void hwa_ins::ins_publish::ClearLidarMapCloud()
{
    if (viewer == nullptr)
        return;

    // Points that are still waiting for the local ENU frame have to go as well,
    // otherwise the next flush would append the stale cloud on top of the new one.
    _pending_lidar_map.clear();
    viewer->ClearLidarMap();
}

void hwa_ins::ins_publish::_flushPendingLidarMap()
{
    if (viewer == nullptr || firstFlag_imu || _pending_lidar_map.empty())
        return;

    VPointCloud local;
    local.reserve(_pending_lidar_map.size());
    for (const auto &p : _pending_lidar_map)
        local.push_back(R_e_n * (p - _init_imupos));
    _pending_lidar_map.clear();
    viewer->AddLidarMapCloud(local);
}

void hwa_ins::ins_publish::UpdateVisualFeatureMap(
    const std::vector<std::pair<double, Eigen::Vector3d>> &ecef_points)
{
    if (viewer == nullptr || ecef_points.empty())
        return;

    // Same frame handling as the lidar map preview: the viewer works in the
    // local ENU frame anchored at the first IMU position, so before that frame
    // exists the points are buffered and flushed by the next UpdateNewState().
    if (firstFlag_imu)
    {
        _pending_vis_feat_map.insert(_pending_vis_feat_map.end(),
                                     ecef_points.begin(), ecef_points.end());
        return;
    }

    std::vector<std::pair<double, Eigen::Vector3d>> local;
    local.reserve(ecef_points.size());
    for (const auto &p : ecef_points)
        local.push_back(std::make_pair(p.first, Eigen::Vector3d(R_e_n * (p.second - _init_imupos))));
    viewer->UpdateVisualFeatureMap(local);
}

void hwa_ins::ins_publish::ClearVisualFeatureMap()
{
    if (viewer == nullptr)
        return;

    // Points that are still waiting for the local ENU frame have to go as well,
    // otherwise the next flush would re-add the stale map on top of the new one.
    _pending_vis_feat_map.clear();
    viewer->ClearVisualFeatureMap();
}

void hwa_ins::ins_publish::_flushPendingVisualFeatureMap()
{
    if (viewer == nullptr || firstFlag_imu || _pending_vis_feat_map.empty())
        return;

    std::vector<std::pair<double, Eigen::Vector3d>> local;
    local.reserve(_pending_vis_feat_map.size());
    for (const auto &p : _pending_vis_feat_map)
        local.push_back(std::make_pair(p.first, Eigen::Vector3d(R_e_n * (p.second - _init_imupos))));
    _pending_vis_feat_map.clear();
    viewer->UpdateVisualFeatureMap(local);
}
