#include "EnvironmentMessages.h"

#include "../../core/MessageFactory.h"
#include "environment.pb.h"

namespace Hesitation::Environment {

using hesitation::messaging::Message;
using Hesitation::Messaging::MessageFactory;

void EnvironmentMessages::RegisterAll() {
    MessageFactory::Register<hesitation::environment::SimulationStart>(
        "environment.simulation_start");

    MessageFactory::Register<hesitation::environment::SimulationStop>(
        "environment.simulation_stop");

    MessageFactory::Register<hesitation::environment::SimulationReset>(
        "environment.simulation_reset");

    MessageFactory::Register<hesitation::environment::SimulationTelemetry>(
        "environment.simulation_telemetry");
}

Message EnvironmentMessages::SimulationStart() {
    return MessageFactory::Build("environment.simulation_start",
                                 hesitation::environment::SimulationStart{});
}

Message EnvironmentMessages::SimulationStop() {
    return MessageFactory::Build("environment.simulation_stop",
                                 hesitation::environment::SimulationStop{});
}

Message EnvironmentMessages::SimulationReset(
    const hesitation::environment::SimulationReset& config) {

    return MessageFactory::Build("environment.simulation_reset", config);
}

Message EnvironmentMessages::SimulationTelemetry(
    const hesitation::environment::SimulationTelemetry& telemetry) {

    return MessageFactory::Build("environment.simulation_telemetry", telemetry);
}

} // namespace Hesitation::Environment