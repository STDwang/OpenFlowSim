add_executable(OFS_Editor
    EditorI18n.h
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

if(WIN32)
    target_link_libraries(OFS_Editor PRIVATE comdlg32)
endif()
