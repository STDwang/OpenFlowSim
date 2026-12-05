# L4 3D 交互编辑器占位 (第 2 周接入 Dear ImGui Docking + ImPlot)
add_library(OFS_Editor INTERFACE)
add_library(ofs::Editor ALIAS OFS_Editor)
target_link_libraries(OFS_Editor INTERFACE ofs::Simu ofs::Bridge ofs::Render)
