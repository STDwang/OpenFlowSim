# L4 现代 OpenGL 4.5 DSA 渲染层占位 (第 2 周接入 GLFW / GLAD / GLM)
add_library(OFS_Render INTERFACE)
add_library(ofs::Render ALIAS OFS_Render)
target_link_libraries(OFS_Render INTERFACE ofs::Core ofs::Interfaces)
