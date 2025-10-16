#ifndef ACTION_CHUNK_MOVING_HPP
#define ACTION_CHUNK_MOVING_HPP

#include <aris.hpp>

namespace action_chunk
{
    class ActionChunkMoving : public aris::core::CloneObject<ActionChunkMoving, aris::plan::Plan>
    {
    public:
        auto virtual prepareNrt()->void;
        auto virtual executeRT()->int;

        virtual ~ActionChunkMoving();
        explicit ActionChunkMoving(const std::string& name = "ActionChunkMoving");
    private:
        struct Imp;
        aris::core::ImpPtr<Imp> imp_;
    };
}

#endif
