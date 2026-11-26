#include "hwa_fgo_baseprocesser.h"
#include "hwa_base_posetrans.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

namespace hwa_fgo {

std::string sensor_node2str(SENSOR_NODE node)
{
    switch (node)
    {
    case GNSS_NODE:
        return "GNSS";
    case UWB_NODE:
        return "UWB";
    case VIS_NODE:
        return "VIS";
    case LIDAR_NODE:
        return "LIDAR";
    case DEFAULT_NODE:
        return "DEFAULT";
    default:
        return "UNKNOWN";
    }
}

void saveMatrix(const Matrix& M, const std::string& filename)
{
    std::ofstream file(filename);
    for (int i = 0; i < M.rows(); i++)
    {
        for (int j = 0; j < M.cols(); j++)
        {
            file << M(i, j);
            if (j != M.cols() - 1)
                file << ",";
        }
        file << "\n";
    }
}

fgo_info::fgo_info()
{
}

fgo_info::fgo_info(set_base* _set)
{
    _pixel_error = dynamic_cast<set_fgopara*>(_set)->pixel_error();
    _laser_cloud_error = dynamic_cast<set_fgopara*>(_set)->laser_cloud_error();
    _acc_n = dynamic_cast<set_fgopara*>(_set)->acc_n();
    _acc_w = dynamic_cast<set_fgopara*>(_set)->acc_w();
    _gyr_n = dynamic_cast<set_fgopara*>(_set)->gyr_n();
    _gyr_w = dynamic_cast<set_fgopara*>(_set)->gyr_w();
    _relative_pos_var = dynamic_cast<set_fgopara*>(_set)->relative_pos_var();
    _relative_rot_var = dynamic_cast<set_fgopara*>(_set)->relative_rot_var();
    _window_size = dynamic_cast<set_fgopara*>(_set)->window_size();
    _local_window = dynamic_cast<set_fgopara*>(_set)->local_window();
}

bool fgo_info::time_to_margin()
{
    return rover_count >= _window_size;
}

bool fgo_info::_get_imu_interval(
    double t0,
    double t1,
    std::vector<std::pair<double, Eigen::Vector3d>>& accVector,
    std::vector<std::pair<double, Eigen::Vector3d>>& gyrVector)
{
    if (_accBuf.empty())
    {
        printf("not receive imu\n");
        return false;
    }

    _accBuf_store = _accBuf;
    _gyrBuf_store = _gyrBuf;

    while (!_accBuf.empty() && _accBuf.front().first <= t0)
    {
        _accBuf.pop();
        if (!_gyrBuf.empty())
            _gyrBuf.pop();
    }
    if (_accBuf.empty() || _gyrBuf.empty())
    {
        _accBuf = _accBuf_store;
        _gyrBuf = _gyrBuf_store;
        return false;
    }
    while (_accBuf.front().first < t1)
    {
        accVector.push_back(_accBuf.front());
        _accBuf.pop();
        gyrVector.push_back(_gyrBuf.front());
        _gyrBuf.pop();
        if (_accBuf.empty() || _gyrBuf.empty())
            break;
    }
    if (!_accBuf.empty() && !_gyrBuf.empty())
    {
        accVector.push_back(_accBuf.front());
        gyrVector.push_back(_gyrBuf.front());
    }

    assert(accVector.size() == gyrVector.size());
    return true;
}

bool fgo_info::_pre_integration(double t1, double t2)
{
    if (t1 < 0 || t1 > t2)
        return false;

    std::vector<std::pair<double, Eigen::Vector3d>> accVector, gyrVector;
    if (!_get_imu_interval(t1, t2, accVector, gyrVector))
        return false;

    for (size_t i = 0; i < accVector.size(); i++)
    {
        double dt;
        if (i == 0)
            dt = accVector[i].first - t1;
        else if (i == accVector.size() - 1)
            dt = t2 - accVector[i - 1].first;
        else
            dt = accVector[i].first - accVector[i - 1].first;

        Eigen::Vector3d linear_acceleration = accVector[i].second;
        Eigen::Vector3d angular_velocity = gyrVector[i].second;

        if (!_first_imu)
        {
            _first_imu = true;
            _acc_0 = linear_acceleration;
            _gyr_0 = angular_velocity;
        }
        if (!_pre_integrations[rover_count])
        {
            _pre_integrations[rover_count] =
                new IntegrationBase{_acc_0, _gyr_0, _Bas[rover_count], _Bgs[rover_count]};
            _pre_integrations[rover_count]->init_ins(
                _acc_n, _acc_w, _gyr_n, _gyr_w, _gravity);
        }
        if (rover_count != 0)
        {
            _pre_integrations[rover_count]->push_back(
                dt, linear_acceleration, angular_velocity);
            _dt_buf[rover_count].push_back(dt);
            _linear_acceleration_buf[rover_count].push_back(linear_acceleration);
            _angular_velocity_buf[rover_count].push_back(angular_velocity);
        }
        _acc_0_store = _acc_0;
        _gyr_0_store = _gyr_0;
        _acc_0 = linear_acceleration;
        _gyr_0 = angular_velocity;
    }

    return true;
}

void fgo_info::_delete_pre_integration()
{
    _accBuf = _accBuf_store;
    _gyrBuf = _gyrBuf_store;
    _acc_0 = _acc_0_store;
    _gyr_0 = _gyr_0_store;

    if (_pre_integrations[rover_count])
        delete _pre_integrations[rover_count];
    _pre_integrations[rover_count] = nullptr;

    _dt_buf[rover_count].clear();
    _linear_acceleration_buf[rover_count].clear();
    _angular_velocity_buf[rover_count].clear();
}

void fgo_info::slide_window()
{
    if (rover_count < _window_size)
        return;

    int drop = _margin_flag == MARGIN_SECOND_NEW ? _margin_drop_index : 0;
    if (drop <= 0 || drop >= rover_count - 1)
    {
        _margin_flag = MARGIN_OLD;
        drop = 0;
    }

    _leave_R = _Rs[drop];
    _leave_T = _Ps[drop];
    _leave_V = _Vs[drop];
    _leave_t = _Time[drop];

    if (_margin_flag == MARGIN_SECOND_NEW)
    {
        const int last = rover_count - 1;
        if (_pre_integrations[drop] && _pre_integrations[last])
        {
            for (size_t k = 0; k < _dt_buf[last].size(); ++k)
            {
                _pre_integrations[drop]->push_back(
                    _dt_buf[last][k],
                    _linear_acceleration_buf[last][k],
                    _angular_velocity_buf[last][k]);
            }
        }
        _dt_buf[drop].insert(
            _dt_buf[drop].end(), _dt_buf[last].begin(), _dt_buf[last].end());
        _linear_acceleration_buf[drop].insert(
            _linear_acceleration_buf[drop].end(),
            _linear_acceleration_buf[last].begin(),
            _linear_acceleration_buf[last].end());
        _angular_velocity_buf[drop].insert(
            _angular_velocity_buf[drop].end(),
            _angular_velocity_buf[last].begin(),
            _angular_velocity_buf[last].end());

        _Time[drop] = _Time[last];
        _Rs[drop] = _Rs[last];
        _Ps[drop] = _Ps[last];
        _Vs[drop] = _Vs[last];
        _Bas[drop] = _Bas[last];
        _Bgs[drop] = _Bgs[last];

        if (_pre_integrations[last])
            delete _pre_integrations[last];
        _pre_integrations[last] = new IntegrationBase{
            _acc_0, _gyr_0, _Bas[last], _Bgs[last]};
        _pre_integrations[last]->init_ins(
            _acc_n, _acc_w, _gyr_n, _gyr_w, _gravity);
        _dt_buf[last].clear();
        _linear_acceleration_buf[last].clear();
        _angular_velocity_buf[last].clear();

        rover_count--;
        return;
    }

    for (int i = 0; i < rover_count - 1; i++)
    {
        _Time[i] = _Time[i + 1];
        _Rs[i].swap(_Rs[i + 1]);
        _Ps[i].swap(_Ps[i + 1]);
        std::swap(_pre_integrations[i], _pre_integrations[i + 1]);
        _dt_buf[i].swap(_dt_buf[i + 1]);
        _linear_acceleration_buf[i].swap(_linear_acceleration_buf[i + 1]);
        _angular_velocity_buf[i].swap(_angular_velocity_buf[i + 1]);
        _Vs[i].swap(_Vs[i + 1]);
        _Bas[i].swap(_Bas[i + 1]);
        _Bgs[i].swap(_Bgs[i + 1]);
    }

    _Rs[rover_count - 1] = _Rs[rover_count - 2];
    _Ps[rover_count - 1] = _Ps[rover_count - 2];
    _Vs[rover_count - 1] = _Vs[rover_count - 2];
    _Bas[rover_count - 1] = _Bas[rover_count - 2];
    _Bgs[rover_count - 1] = _Bgs[rover_count - 2];

    if (_pre_integrations[rover_count - 1])
        delete _pre_integrations[rover_count - 1];
    _pre_integrations[rover_count - 1] = new IntegrationBase{
        _acc_0, _gyr_0, _Bas[rover_count - 1], _Bgs[rover_count - 1]};
    _pre_integrations[rover_count - 1]->init_ins(
        _acc_n, _acc_w, _gyr_n, _gyr_w, _gravity);
    _dt_buf[rover_count - 1].clear();
    _linear_acceleration_buf[rover_count - 1].clear();
    _angular_velocity_buf[rover_count - 1].clear();

    while (_map_motion.rbegin()->first - _map_motion.begin()->first > 60 * 10)
        _map_motion.erase(std::begin(_map_motion));

    rover_count--;
}

void fgo_info::printSlidingWindowStates() const
{
    std::cout << std::fixed << std::setprecision(10);
    std::cout << "\n================ Sliding Window States ================\n";

    for (int i = 0; i < rover_count; ++i)
    {
        std::cout << "Frame [" << i << "]\n";
        std::cout << "  P  = (" << _para_pose[i][0] << ", "
                  << _para_pose[i][1] << ", " << _para_pose[i][2] << ")\n";
        std::cout << "  Q  = (" << _para_pose[i][3] << ", "
                  << _para_pose[i][4] << ", " << _para_pose[i][5] << ", "
                  << _para_pose[i][6] << ")\n";
        std::cout << "  V  = (" << _para_speed_bias[i][0] << ", "
                  << _para_speed_bias[i][1] << ", "
                  << _para_speed_bias[i][2] << ")\n";
        std::cout << "  Ba = (" << _para_speed_bias[i][3] << ", "
                  << _para_speed_bias[i][4] << ", "
                  << _para_speed_bias[i][5] << ")\n";
        std::cout << "  Bg = (" << _para_speed_bias[i][6] << ", "
                  << _para_speed_bias[i][7] << ", "
                  << _para_speed_bias[i][8] << ")\n";
        std::cout << "-------------------------------------------------------\n";
    }

    std::cout << "=======================================================\n";
}

void fgo_info::setGlobalAnchor(
    const Triple& p_ecef, const Eigen::Matrix3d& R_n_e)
{
    _anc_ecef = p_ecef;
    _R_ecef_enu = R_n_e;
    _R_enu_ecef = _R_ecef_enu.transpose();
    _para_anc_ecef[0] = p_ecef(0);
    _para_anc_ecef[1] = p_ecef(1);
    _para_anc_ecef[2] = p_ecef(2);
    _para_yaw_enu_local[0] = 0.0;
}

Eigen::Matrix3d fgo_info::_localYaw() const
{
    return Eigen::AngleAxisd(
        _para_yaw_enu_local[0], Eigen::Vector3d::UnitZ())
        .toRotationMatrix();
}

Triple fgo_info::_toEcef(const Triple& p_local) const
{
    return Triple(_anc_ecef + _R_ecef_enu * (_localYaw() * p_local));
}

Triple fgo_info::_toLocal(const Triple& p_ecef) const
{
    return Triple(
        _localYaw().transpose() * (_R_enu_ecef * (p_ecef - _anc_ecef)));
}

Triple fgo_info::_vecToLocal(const Triple& v_ecef) const
{
    return Triple(_localYaw().transpose() * (_R_enu_ecef * v_ecef));
}

Eigen::Matrix3d fgo_info::_rotToLocal(
    const Eigen::Matrix3d& R_ecef_body) const
{
    return _localYaw().transpose() * _R_enu_ecef * R_ecef_body;
}

Eigen::Matrix3d fgo_info::_rotToEcef(
    const Eigen::Matrix3d& R_local_body) const
{
    return _R_ecef_enu * (_localYaw() * R_local_body);
}

baseprocesser::baseprocesser()
{
}

baseprocesser::baseprocesser(const baseprocesser& B)
    : _gset(B._gset)
    , _sins(B._sins)
    , _shm(B._shm)
    , _fgo_info(B._fgo_info)
    , _name(B._name)
    , TimeStamp(B.TimeStamp)
    , beg(B.beg)
    , end(B.end)
    , _spdlog(B._spdlog)
{
}

baseprocesser::baseprocesser(const baseprocesser& B, SENSOR_NODE node_type)
    : _gset(B._gset)
    , _sins(B._sins)
    , _shm(B._shm)
    , _fgo_info(B._fgo_info)
    , _name(B._name)
    , _node(node_type)
    , TimeStamp(B.TimeStamp)
    , beg(B.beg)
    , end(B.end)
    , _spdlog(B._spdlog)
{
}

baseprocesser::baseprocesser(
    std::shared_ptr<set_base> gset,
    base_log spdlog,
    std::string name,
    base_time _beg,
    base_time _end)
    : _gset(gset)
    , _sins(std::make_shared<hwa_ins::ins_obj>(gset.get()))
    , _shm(std::make_shared<hwa_ins::ins_scheme>(gset.get()))
    , _fgo_info(std::make_shared<fgo_info>(gset.get()))
    , _name(name)
    , TimeStamp(_beg)
    , beg(_beg)
    , end(_end)
    , _spdlog(spdlog)
{
}

baseprocesser::baseprocesser(
    std::shared_ptr<set_base> gset,
    base_log spdlog,
    std::string name,
    SENSOR_NODE node_type,
    base_time _beg,
    base_time _end)
    : _gset(gset)
    , _sins(std::make_shared<hwa_ins::ins_obj>(gset.get()))
    , _shm(std::make_shared<hwa_ins::ins_scheme>(gset.get()))
    , _fgo_info(std::make_shared<fgo_info>(gset.get()))
    , _name(name)
    , _node(node_type)
    , TimeStamp(_beg)
    , beg(_beg)
    , end(_end)
    , _spdlog(spdlog)
{
}

baseprocesser::~baseprocesser()
{
}

double baseprocesser::dTime()
{
    return TimeStamp.sow() + TimeStamp.dsec();
}

base_time& baseprocesser::Time()
{
    return TimeStamp;
}

base_time& baseprocesser::_beg()
{
    return beg;
}

base_time& baseprocesser::_end()
{
    return end;
}

fgo_info* baseprocesser::info() const
{
    return _fgo_info.get();
}

int baseprocesser::ProcessOneEpoch()
{
    return 1;
}

void baseprocesser::AddData(base_data*)
{
}

void baseprocesser::timesynchronization(base_time)
{
}

bool baseprocesser::_time_valid(base_time)
{
    return true;
}

MEAS_TYPE baseprocesser::_getPOS(
    base_time, base_posdata::data_pos&, MEAS_INFO&)
{
    return NO_MEAS;
}

bool baseprocesser::_init()
{
    return true;
}

bool baseprocesser::load_data()
{
    return true;
}

void baseprocesser::_addResidualBlocks(ceres::Problem&)
{
}

void baseprocesser::_addMarginInfo()
{
}

template <class T1, class T2>
void baseprocesser::m_out(T1 const& name, T2 const& matrix)
{
    std::cout << name << std::endl;
    std::cout << std::fixed << std::setprecision(6)
              << std::setw(15) << matrix << std::endl;
}

bool baseprocesser::timecheck()
{
    return TimeStamp <= end && TimeStamp >= beg;
}

bool baseprocesser::check_same_node()
{
    const double curr_t = dTime();
    if (_fgo_info->rover_count != 0 &&
        fabs(curr_t - _fgo_info->_Time[_fgo_info->rover_count - 1]) < 0.0025)
    {
        return true;
    }
    return false;
}

Matrix baseprocesser::_getPx()
{
    return _sins->Pk;
}

bool baseprocesser::new_node_inserted()
{
    return _fgo_info->new_state_inserted;
}

bool baseprocesser::_time_to_margin()
{
    return _fgo_info->time_to_margin();
}

void baseprocesser::reset_status()
{
    _fgo_info->new_state_inserted = false;
}

void baseprocesser::set_solver_flag(SOLVER_FLAG flag)
{
    _fgo_info->_solver_flag = flag;
}

SOLVER_FLAG baseprocesser::_get_solver_flag()
{
    return _fgo_info->_solver_flag;
}

void baseprocesser::_set_frame_pose()
{
    if (_node != VIS_NODE)
    {
        const auto vis_it = _fgo_info->_Node_index.find(VIS_NODE);
        if (vis_it != _fgo_info->_Node_index.end() && !vis_it->second.empty())
        {
            int nearest = -1;
            double best = std::numeric_limits<double>::max();
            for (int node : vis_it->second)
            {
                if (node < 0 || node >= _fgo_info->rover_count)
                    continue;
                const double dt =
                    std::fabs(_fgo_info->_Time[node] - dTime());
                if (dt < best)
                {
                    best = dt;
                    nearest = node;
                }
            }
            if (nearest >= 0)
            {
                _fgo_info->_Node_index[_node].push_back(nearest);
                return;
            }
        }
    }

    if (check_same_node())
    {
        _fgo_info->_Node_index[_node].push_back(
            _fgo_info->rover_count - 1);
        return;
    }
    _fgo_info->_Node_index[_node].push_back(_fgo_info->rover_count);

    Eigen::Quaterniond e_q(
        _sins->qeb.q0,
        _sins->qeb.q1,
        _sins->qeb.q2,
        _sins->qeb.q3);
    e_q.normalized();
    _fgo_info->_Rs[_fgo_info->rover_count] = e_q.toRotationMatrix();
    _fgo_info->_Ps[_fgo_info->rover_count] = _sins->pos_ecef;
    _fgo_info->_Vs[_fgo_info->rover_count] = _sins->ve;
    _fgo_info->_Bas[_fgo_info->rover_count] = _sins->db;
    _fgo_info->_Bgs[_fgo_info->rover_count] = _sins->eb;
    _fgo_info->_Time[_fgo_info->rover_count] = dTime();
    _fgo_info->new_state_inserted = true;

    if (_fgo_info->rover_count == 0 && _fgo_info->_anc_ecef.isZero())
        _fgo_info->setGlobalAnchor(_sins->pos_ecef, _sins->eth.Cen);

    _fgo_info->_pre_integration(
        _fgo_info->_last_pre_integration_time, dTime());
    _fgo_info->_last_pre_integration_time = dTime();

    _fgo_info->rover_count++;
}

void baseprocesser::_delete_frame_pose()
{
    if (_fgo_info->_Node_index[_node].empty())
        return;

    _fgo_info->_Node_index[_node].pop_back();

    for (auto iter : _fgo_info->_Node_index)
    {
        if (std::find(
                iter.second.begin(),
                iter.second.end(),
                _fgo_info->rover_count - 1) != iter.second.end())
        {
            return;
        }
    }

    _fgo_info->rover_count--;

    _fgo_info->_Rs[_fgo_info->rover_count].setZero();
    _fgo_info->_Ps[_fgo_info->rover_count].setZero();
    _fgo_info->_Vs[_fgo_info->rover_count].setZero();
    _fgo_info->_Bas[_fgo_info->rover_count].setZero();
    _fgo_info->_Bgs[_fgo_info->rover_count].setZero();
    _fgo_info->_Time[_fgo_info->rover_count] = 0;
    _fgo_info->new_state_inserted = false;

    if (_fgo_info->rover_count > 0)
    {
        _fgo_info->_last_pre_integration_time =
            _fgo_info->_Time[_fgo_info->rover_count - 1];
    }
    else
    {
        _fgo_info->_last_pre_integration_time = -1;
    }

    _fgo_info->_delete_pre_integration();
}

void baseprocesser::_fgo_vector_to_double()
{
    for (int i = 0; i <= _fgo_info->rover_count - 1; i++)
    {
        Triple p = _fgo_info->_Ps[i];
        Eigen::Matrix3d R = _fgo_info->_Rs[i];
        Triple v = _fgo_info->_Vs[i];
        if (_fgo_info->_local_window)
        {
            p = _fgo_info->_toLocal(p);
            R = _fgo_info->_rotToLocal(R);
            v = _fgo_info->_vecToLocal(v);
        }

        _fgo_info->_para_pose[i][0] = p.x();
        _fgo_info->_para_pose[i][1] = p.y();
        _fgo_info->_para_pose[i][2] = p.z();

        Eigen::Quaterniond q{R};
        _fgo_info->_para_pose[i][3] = q.x();
        _fgo_info->_para_pose[i][4] = q.y();
        _fgo_info->_para_pose[i][5] = q.z();
        _fgo_info->_para_pose[i][6] = q.w();

        _fgo_info->_para_speed_bias[i][0] = v.x();
        _fgo_info->_para_speed_bias[i][1] = v.y();
        _fgo_info->_para_speed_bias[i][2] = v.z();
        _fgo_info->_para_speed_bias[i][3] = _fgo_info->_Bas[i].x();
        _fgo_info->_para_speed_bias[i][4] = _fgo_info->_Bas[i].y();
        _fgo_info->_para_speed_bias[i][5] = _fgo_info->_Bas[i].z();
        _fgo_info->_para_speed_bias[i][6] = _fgo_info->_Bgs[i].x();
        _fgo_info->_para_speed_bias[i][7] = _fgo_info->_Bgs[i].y();
        _fgo_info->_para_speed_bias[i][8] = _fgo_info->_Bgs[i].z();
    }
}

void baseprocesser::_fgo_double_to_vector()
{
    const int count = _fgo_info->rover_count;
    if (count <= 0)
        return;

    const bool apply_gauge = _fgo_info->_vins_gauge_enabled;
    Eigen::Matrix3d C_enu2ecef = Eigen::Matrix3d::Identity();
    Eigen::Vector3d gauge_anchor = Eigen::Vector3d::Zero();
    if (apply_gauge && !_fgo_info->_local_window)
    {
        gauge_anchor = _fgo_info->_Ps[0];
        C_enu2ecef = hwa_base::Cen(
            hwa_base::Cart2Geod(gauge_anchor, false));
    }

    auto param_rot_to_gauge = [&](const Eigen::Matrix3d& R) {
        return _fgo_info->_local_window
            ? R : C_enu2ecef.transpose() * R;
    };
    auto param_pos_to_gauge = [&](const Triple& p) {
        return _fgo_info->_local_window
            ? p : Triple(C_enu2ecef.transpose() * (p - gauge_anchor));
    };
    auto param_vel_to_gauge = [&](const Triple& v) {
        return _fgo_info->_local_window
            ? v : Triple(C_enu2ecef.transpose() * v);
    };

    const Eigen::Matrix3d origin_R0 = _fgo_info->_local_window
        ? _fgo_info->_rotToLocal(_fgo_info->_Rs[0])
        : (apply_gauge
            ? C_enu2ecef.transpose() * _fgo_info->_Rs[0]
            : _fgo_info->_Rs[0]);
    const Triple origin_P0 = _fgo_info->_local_window
        ? _fgo_info->_toLocal(_fgo_info->_Ps[0])
        : (apply_gauge
            ? Triple(C_enu2ecef.transpose() *
                (_fgo_info->_Ps[0] - gauge_anchor))
            : _fgo_info->_Ps[0]);
    Eigen::Matrix3d R00 = Eigen::Quaterniond(
        _fgo_info->_para_pose[0][6],
        _fgo_info->_para_pose[0][3],
        _fgo_info->_para_pose[0][4],
        _fgo_info->_para_pose[0][5])
        .normalized()
        .toRotationMatrix();
    if (apply_gauge)
        R00 = param_rot_to_gauge(R00);

    Eigen::Matrix3d rot_diff = Eigen::Matrix3d::Identity();
    if (apply_gauge)
    {
        const Eigen::Vector3d origin_ypr =
            base_att_trans::m2att(origin_R0);
        const Eigen::Vector3d optimized_ypr =
            base_att_trans::m2att(R00);
        const double y_diff = origin_ypr.z() - optimized_ypr.z();
        std::cout << "y_diff: " << y_diff / hwa_pi * 180 << std::endl;
        rot_diff = base_att_trans::a2mat(Triple{0, 0, y_diff});

        if (std::abs(std::abs(origin_ypr.x() / hwa_pi * 180) - 90.0) < 1.0 ||
            std::abs(
                std::abs(optimized_ypr.x() / hwa_pi * 180) - 90.0) < 1.0)
        {
            rot_diff = origin_R0 * R00.transpose();
        }
    }

    Triple optimized_P0(
        _fgo_info->_para_pose[0][0],
        _fgo_info->_para_pose[0][1],
        _fgo_info->_para_pose[0][2]);
    if (apply_gauge)
        optimized_P0 = param_pos_to_gauge(optimized_P0);

    for (int i = 0; i < count; i++)
    {
        Eigen::Matrix3d R = Eigen::Quaterniond(
            _fgo_info->_para_pose[i][6],
            _fgo_info->_para_pose[i][3],
            _fgo_info->_para_pose[i][4],
            _fgo_info->_para_pose[i][5])
            .normalized()
            .toRotationMatrix();
        Triple p(
            _fgo_info->_para_pose[i][0],
            _fgo_info->_para_pose[i][1],
            _fgo_info->_para_pose[i][2]);
        Triple v(
            _fgo_info->_para_speed_bias[i][0],
            _fgo_info->_para_speed_bias[i][1],
            _fgo_info->_para_speed_bias[i][2]);

        if (apply_gauge)
        {
            R = param_rot_to_gauge(R);
            p = param_pos_to_gauge(p);
            v = param_vel_to_gauge(v);
            R = rot_diff * R;
            p = rot_diff * (p - optimized_P0) + origin_P0;
            v = rot_diff * v;
        }

        if (_fgo_info->_local_window)
        {
            R = _fgo_info->_rotToEcef(R);
            p = _fgo_info->_toEcef(p);
            v = _fgo_info->_R_ecef_enu *
                (_fgo_info->_localYaw() * v);
        }
        else if (apply_gauge)
        {
            R = C_enu2ecef * R;
            p = Triple(gauge_anchor + C_enu2ecef * p);
            v = Triple(C_enu2ecef * v);
        }

        _fgo_info->_Rs[i] = R;
        _fgo_info->_Ps[i] = p;
        _fgo_info->_Vs[i] = v;
        _fgo_info->_Bas[i] = Eigen::Vector3d(
            _fgo_info->_para_speed_bias[i][3],
            _fgo_info->_para_speed_bias[i][4],
            _fgo_info->_para_speed_bias[i][5]);
        _fgo_info->_Bgs[i] = Eigen::Vector3d(
            _fgo_info->_para_speed_bias[i][6],
            _fgo_info->_para_speed_bias[i][7],
            _fgo_info->_para_speed_bias[i][8]);
    }
}

void baseprocesser::_refine_frame_pose(const SO3& _R, const Triple& _t)
{
    for (int i = 0; i < _fgo_info->rover_count; i++)
    {
        _fgo_info->_Rs[i] = _R * _fgo_info->_Rs[i];
        _fgo_info->_Ps[i] = _R * _fgo_info->_Ps[i] + _t;
        _fgo_info->_Vs[i] = _R * _fgo_info->_Vs[i];
    }
}

void baseprocesser::printSlidingWindowStates() const
{
    _fgo_info->printSlidingWindowStates();
}

void baseprocesser::motion_insert(base_time time, MOTION_TYPE type)
{
    _fgo_info->_map_motion.insert(std::make_pair(time, type));
}

void baseprocesser::slide_window()
{
    _fgo_info->slide_window();
}

const std::vector<int>& baseprocesser::_node_index_copy()
{
    return _fgo_info->_Node_index[_node];
}

std::vector<int>& baseprocesser::_node_index()
{
    return _fgo_info->_Node_index[_node];
}

SENSOR_NODE baseprocesser::_get_node_type()
{
    return _node;
}

}  // namespace hwa_fgo
