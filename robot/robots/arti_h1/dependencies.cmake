# ARTI-H1 top-level dependencies (included from the top-level CMakeLists.txt before hardware/, so the imported
# targets are visible everywhere).
# ESP32 safety link frame codec (humanoid-interfaces safety_frame/, the one copy shared with the firmware):
# humanoid_interfaces::safety_frame from the colcon workspace (or a sourced one in a plain build). Without it
# hardware/safety builds the codec from a humanoid-interfaces checkout (HUMANOID_INTERFACES_DIR).
find_package(humanoid_interfaces QUIET)
