add_library(k1sim_module_simulation STATIC src/Jersey.cpp src/SimCore.cpp src/Simulation.cpp)
target_link_libraries(
  k1sim_module_simulation
  PUBLIC k1sim_shared
  PRIVATE nlohmann_json::nlohmann_json
)

# Jersey numbers: stb_truetype and Roboto, both shipped with the fetched Dear ImGui sources (MIT, Apache-2.0)
target_include_directories(k1sim_module_simulation PRIVATE ${imgui_SOURCE_DIR})
target_compile_definitions(
  k1sim_module_simulation PRIVATE K1SIM_JERSEY_FONT="${imgui_SOURCE_DIR}/misc/fonts/Roboto-Medium.ttf"
)
