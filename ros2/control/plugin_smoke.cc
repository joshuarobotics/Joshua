#include <exception>
#include <iostream>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"

int main() {
  constexpr char kMock[] = "mock_components/GenericSystem";
  try {
    pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
        "hardware_interface", "hardware_interface::SystemInterface");
    auto mock = loader.createUniqueInstance(kMock);
    std::cout << "Loaded " << kMock << " from " << loader.getClassLibraryPath(kMock) << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Failed to load " << kMock << ": " << error.what()
              << "\nCheck ros-jazzy-hardware-interface and source /opt/ros/jazzy/setup.bash "
                 "to set AMENT_PREFIX_PATH and LD_LIBRARY_PATH.\n";
    return 1;
  }
}
