add_executable(OFS_Editor
    EditorMain.cpp
)

target_link_libraries(OFS_Editor
    PRIVATE
        ofs::Simu
        ofs::Bridge
        ofs::Render
        ofs::ext_imgui
        glfw
)
