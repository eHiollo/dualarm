#include "action_chunk_moving.hpp"
#include <cmath>
#include <sstream>

using namespace std;

namespace action_chunk
{
    struct ActionChunkMoving::Imp {
        // store whether initialized
        bool init{false};
        // parsed 2D action chunk: rows x cols
        std::vector<std::vector<double>> rows;
        // current row index
        std::size_t idx{0};
        // interval (in counts) to hold each row
        int interval{100};
        // start count when running
        int start_count{0};
    };

    auto ActionChunkMoving::prepareNrt()->void
    {
        for (auto &m : motorOptions()) m = aris::plan::Plan::CHECK_NONE | aris::plan::Plan::NOT_CHECK_POS_CONTINUOUS_SECOND_ORDER;
    }

    auto ActionChunkMoving::executeRT()->int
    {

        // Access modelBase and controller
        auto &dualArm = dynamic_cast<aris::dynamic::MultiModel&>(modelBase()[0]);
        auto &arm1 = dualArm.subModels().at(0);
        auto &arm2 = dualArm.subModels().at(1);
        auto &model_a1 = dynamic_cast<aris::dynamic::Model&>(arm1);
        auto &model_a2 = dynamic_cast<aris::dynamic::Model&>(arm2);

        // Read parameter 'action_chunk' or 'action_chunk_positions' if provided (as string or flat array)
        try {
            // allow specifying interval per row (single-argument API)
            try { imp_->interval = this->int32Param("action_chunk_interval"); } catch(...) { }

            // Try to read flattened numbers from string parameter named "action_chunk" or "action_chunk_positions"
            std::string s;
            try { s = this->stringParam("action_chunk"); } catch(...) { s.clear(); }
            if (s.empty()) {
                try { s = this->stringParam("action_chunk_positions"); } catch(...) { s.clear(); }
            }

            if (!s.empty()) {
                std::vector<double> flat;
                std::stringstream ss(s);
                double v;
                while (ss >> v) {
                    flat.push_back(v);
                    if (ss.peek() == ',') ss.ignore();
                }
                if (!flat.empty()) {
                    size_t cols = 7;
                    if (flat.size() % 12 == 0) cols = 12;
                    else if (flat.size() % 6 == 0) cols = 6;
                    else if (flat.size() % 7 == 0) cols = 7;
                    imp_->rows.clear();
                    for (size_t i = 0; i < flat.size(); i += cols) {
                        std::vector<double> r;
                        for (size_t j = 0; j < cols; ++j) r.push_back(flat[i + j]);
                        imp_->rows.push_back(r);
                    }
                }
            }
        } catch (...) {
            // ignore param errors
        }

        // If still empty, use a safe default single row (6 zeros)
        if (imp_->rows.empty()) imp_->rows.push_back(std::vector<double>{0,0,0,0,0,0});

        // Set start count on first run
        if (!imp_->init) {
            imp_->init = true;
            imp_->start_count = count();
            imp_->idx = 0;
        }

        // determine which row to apply depending on elapsed counts
        int elapsed = count() - imp_->start_count;
        std::size_t row_index = imp_->idx;
        if (imp_->interval > 0) row_index = (elapsed / imp_->interval) % imp_->rows.size();

        // interpret row as joint angles: first 6 elements are joint positions (rad)
        const auto &row = imp_->rows[row_index];
        if (row.size() >= 6) {
            for (size_t i = 0; i < 6; ++i) {
                try {
                    controller()->motorPool()[i].setTargetPos(row[i]);
                } catch(...) {
                    mout() << "ActionChunkMoving: failed to set motor " << i << " for row " << row_index << std::endl;
                }
            }
        } else {
            mout() << "ActionChunkMoving: row " << row_index << " has fewer than 6 values, skipping" << std::endl;
        }

        // ignore 7th column (gripper) as this robot has no gripper; only use first 6 values as joint angles

        // Keep Plan running for a short time then exit
        if (count() < 1000) return 1000 - count();
        return 0;
    }

    ActionChunkMoving::ActionChunkMoving(const std::string &name)
    {
        aris::core::fromXmlString(command(), "<Command name=\"action_chunk_moving\"/>");
    }

    ActionChunkMoving::~ActionChunkMoving() = default;

    ARIS_REGISTRATION{
        aris::core::class_<ActionChunkMoving>("ActionChunkMoving").inherit<aris::plan::Plan>();
    }
}
