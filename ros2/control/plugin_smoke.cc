#include <exception>
#include <iostream>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"

int main() {
  const char* plugin = "mock_components/GenericSystem";
  try {
    pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
        "hardware_interface", "hardware_interface::SystemInterface");
    for (const char* name : {"mock_components/GenericSystem", "joshua_control/BoardSystem"}) {
      plugin = name;
      auto instance = loader.createUniqueInstance(plugin);
      std::cout << "Loaded " << plugin << " from " << loader.getClassLibraryPath(plugin) << '\n';
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Failed to load " << plugin << ": " << error.what()
              << "\nCheck ros-jazzy-hardware-interface and source /opt/ros/jazzy/setup.bash "
                 "to set AMENT_PREFIX_PATH and LD_LIBRARY_PATH.\n";
    return 1;
  }
}
