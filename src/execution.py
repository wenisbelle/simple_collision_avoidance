from gradysim.simulator.handler.communication import CommunicationHandler, CommunicationMedium
from gradysim.simulator.handler.mobility import MobilityHandler
from gradysim.simulator.handler.timer import TimerHandler
from gradysim.simulator.handler.visualization import VisualizationHandler, VisualizationConfiguration
from gradysim.simulator.simulation import SimulationBuilder, SimulationConfiguration

from protocol import SimpleUAVProtocol, drone_protocol_factory


TEST_SCENARIOS = [0, 1, 2, 3, 4, 5, 6]


def run_scenario(test_scenario):
    print(f"\n=== Starting test scenario {test_scenario} ===")

    # Configuring simulation
    config = SimulationConfiguration(
        duration=30,
        real_time=True
    )
    builder = SimulationBuilder(config)

    ConfiguredDrone = drone_protocol_factory(
        test_number=test_scenario,
    )

    if test_scenario == 0:
        builder.add_node(ConfiguredDrone, (-25, 0, 10))
        builder.add_node(ConfiguredDrone, (25, 0, 10))

    elif test_scenario == 1:
        builder.add_node(ConfiguredDrone, (-25, 0, 10))
        builder.add_node(ConfiguredDrone, (0, -25, 10))

    elif test_scenario == 2:
        builder.add_node(ConfiguredDrone, (-25, -25, 10))
        builder.add_node(ConfiguredDrone, (25, -25, 10))

    elif test_scenario == 3:
        builder.add_node(ConfiguredDrone, (-30, 0, 10))  # Trailing drone
        builder.add_node(ConfiguredDrone, (-15, 0, 10))  # Lead drone
        builder.add_node(ConfiguredDrone, (25, 0, 10))   # Opposite drone

    elif test_scenario == 4:
        builder.add_node(ConfiguredDrone, (-25, 0, 10))  # Trailing drone
        builder.add_node(ConfiguredDrone, (25, 0, 10))   # Opposite drone
        builder.add_node(ConfiguredDrone, (-15, 0, 10))  # Lead drone

    elif test_scenario == 5:
        builder.add_node(ConfiguredDrone, (25, 0, 10))   # Opposite drone
        builder.add_node(ConfiguredDrone, (-30, 0, 10))  # Trailing drone
        builder.add_node(ConfiguredDrone, (-15, 0, 10))  # Lead drone

    elif test_scenario == 6:
        builder.add_node(ConfiguredDrone, (-25, -25, 10))
        builder.add_node(ConfiguredDrone, (25, -25, 10))
        builder.add_node(ConfiguredDrone, (-25, 25, 10))

    builder.add_handler(TimerHandler())
    builder.add_handler(CommunicationHandler(CommunicationMedium(
        transmission_range=30
    )))
    builder.add_handler(MobilityHandler())
    builder.add_handler(VisualizationHandler(VisualizationConfiguration(
        x_range=(-100, 100),
        y_range=(-100, 100),
        z_range=(0, 30),
        open_browser=True
    )))

    simulation = builder.build()
    simulation.start_simulation()

    print(f"Finished test scenario {test_scenario}")


def main():
    for test_scenario in TEST_SCENARIOS:
        run_scenario(test_scenario)

    print("\nAll test scenarios finished.")


if __name__ == "__main__":
    main()