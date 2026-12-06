#include "core_ai/__init__.hpp"
#include "core_ai/decision_engine/engine.hpp"
namespace CoreAI {
namespace { DecisionEngine engine; }
void initialize_subsystems(){engine.init();}
void execute_tick(){engine.evaluate_tactical_state();}
}
