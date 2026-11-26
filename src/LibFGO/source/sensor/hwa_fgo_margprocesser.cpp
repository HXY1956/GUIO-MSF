#include "hwa_fgo_margprocesser.h"
#include "hwa_base_timecost.h"
#include <iostream>

using namespace std;

namespace hwa_fgo {

    void margprocesser::reset() {
        _fgo_info->marginalization_info = new MarginalizationInfo();
        _fgo_info->addr_shift.clear();
    }

    void margprocesser::_addResidualBlocks(ceres::Problem& problem) {
        _fgo_info->cost = 0;
        std::vector<double> residuals;

        if (_fgo_info->_last_marginalization_info && _fgo_info->_last_marginalization_info->valid)
        {
            MarginalizationFactor* marginalization_factor = new MarginalizationFactor(_fgo_info->_last_marginalization_info);
            problem.AddResidualBlock(marginalization_factor, NULL, _fgo_info->_last_marginalization_parameter_blocks);

            //problem.Evaluate(
            //    ceres::Problem::EvaluateOptions(),
            //    &cost,
            //    &residuals,
            //    nullptr,
            //    nullptr);

            //std::cout
            //    << std::fixed 
            //    << std::setprecision(6)
            //    << "marginalization cost: "
            //    << cost
            //    << std::endl;
        }
    }

    void margprocesser::_addMarginInfo() {
		
        if (_fgo_info->_last_marginalization_info && _fgo_info->_last_marginalization_info->valid)
        {
            const bool second_new = _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW;
            const int drop = second_new ? _fgo_info->_margin_drop_index : 0;
            vector<int> drop_set;
            for (int i = 0; i < static_cast<int>(_fgo_info->_last_marginalization_parameter_blocks.size()); i++)
            {
                double* block = _fgo_info->_last_marginalization_parameter_blocks[i];
                if ((!second_new && (block == _fgo_info->_para_pose[0] || block == _fgo_info->_para_speed_bias[0])) || (second_new && block == _fgo_info->_para_pose[drop]))
                    drop_set.push_back(i);
            }
            if (drop_set.empty()) return;

            MarginalizationFactor* marginalization_factor = new MarginalizationFactor(_fgo_info->_last_marginalization_info);
            ResidualBlockInfo* residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL, _fgo_info->_last_marginalization_parameter_blocks, drop_set);
            _fgo_info->marginalization_info->addResidualBlockInfo(residual_block_info);
        }
    }

    int margprocesser::ProcessOneEpoch() {
        if (_fgo_info->marginalization_info == nullptr ||
            _fgo_info->marginalization_info->factors.empty())
        {
            delete _fgo_info->marginalization_info;
            _fgo_info->marginalization_info = nullptr;
            return 1;
        }

        _fgo_info->marginalization_info->preMarginalize();
        _fgo_info->marginalization_info->marginalize();

        vector<double*> parameter_blocks = _fgo_info->marginalization_info->getParameterBlocks(_fgo_info->addr_shift); /// reserved parameters

        _fgo_info->_last_marginalization_parameter_blocks = parameter_blocks;

        if (_fgo_info->_last_marginalization_info) {
            delete _fgo_info->_last_marginalization_info;
            _fgo_info->_last_marginalization_info = nullptr;
        }
            
        _fgo_info->_last_marginalization_info = _fgo_info->marginalization_info;

        if (_fgo_info->_last_marginalization_info->factors.size() == 0)
            _fgo_info->_last_marginalization_info->valid = false;

        return 1;
    }
}

