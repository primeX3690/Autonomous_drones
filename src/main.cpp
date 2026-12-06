#include "core_ai/flight_dynamics/six_dof.hpp"
#include "core_ai/decision_engine/engine.hpp"
#include "research/research_suite.hpp"
#include "research/edge_case_monitor.hpp"
#include "failure_modes/safety_registry.hpp"
#include "platform/host_hardware_adapter.hpp"
#include "security/pqc_crypto.hpp"
#include <iostream>

int main() {
    Platform::HostHardwareAdapter hw;
    Platform::TelemetryFrame frame{};
    if (!hw.read_telemetry(frame)) {
        std::cerr << "Telemetry unavailable\n";
        return 1;
    }

    CoreAI::SixDOFSimulator sim;
    sim.init();
    // Generic test fixture only. Replace with a partner-approved airframe profile
    // before any aircraft-specific analysis; these values are not a UAV design.
    if (!sim.configure(CoreAI::SimulationParameters{})) {
        std::cerr << "Simulation parameter validation failed\n";
        return 2;
    }
    if (!sim.update_dynamics({0, 0, 0}, {0, 0, 0}, 0.01)) {
        std::cerr << "Simulation step rejected\n";
        return 3;
    }

    Research::CommunicationResilienceMonitor link;
    const auto link_report = link.evaluate({frame.snr_db, 0.01, 12.0, true});
    std::uint32_t edge_count = 0;
    (void)Research::edge_case_catalog(edge_count);
    std::uint32_t fail_count = 0;
    (void)FailureModes::fail_safe_catalog(fail_count);
    FailureModes::SafetySupervisor supervisor;
    const auto safety = supervisor.evaluate(FailureModes::SafetyInputs{});
    CoreAI::DecisionEngine decisions;
    decisions.init();
    const auto readiness = decisions.evaluate_research_state(CoreAI::ResearchDecisionInputs{});

    std::cout << "Autonomous Aerospace Research Demonstrator (SIMULATION ONLY)\n"
              << "adapter=" << (hw.is_simulated() ? "SIMULATED" : "HARDWARE") << "\n"
              << "telemetry_sequence=" << frame.sequence << "\n"
              << "link_quality=" << link_report.quality_score << "\n"
              << "6DOF_position_down_m=" << sim.get_state().position_ned_m.z << "\n"
              << "registered_edge_cases=" << edge_count << "\n"
              << "registered_fail_safe_policies=" << fail_count << "\n"
              << "safety_supervisor=" << (safety.state == FailureModes::SupervisorState::ReadyForSimulation ? "READY_FOR_SIMULATION" : "NOT_READY") << "\n"
              << "research_readiness=" << (readiness.state == CoreAI::ResearchDecisionState::READY ? "READY" : "REVIEW_REQUIRED") << "\n"
              << "NOTE: generic 25 kg simulator fixture is not a platform mass specification.\n";

    Security::PostQuantumCrypto pqc;
    if (!pqc.init() || !pqc.establish_demo_session())
        std::cout << "PQC provider unavailable: secure channel disabled (fail-closed)\n";
    else
        std::cout << "ML-KEM-768 + AES-256-GCM local loopback demo ready (not a deployed peer protocol)\n";
    return 0;
}
