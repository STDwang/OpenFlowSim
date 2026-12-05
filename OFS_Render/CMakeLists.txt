# GLAD OpenGL 4.5 Core 静态封装 (屏蔽外部 C 代码警告)
add_library(ofs_ext_glad STATIC
    thirdparty/glad/src/gl.c
)
target_include_directories(ofs_ext_glad
    SYSTEM PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/glad/include"
)
if(MSVC)
    target_compile_options(ofs_ext_glad PRIVATE /W0)
endif()

add_library(OFS_Render STATIC
    GlShaderProgram.h
    GlShaderProgram.cpp
    OrbitCamera.h
    OrbitCamera.cpp
    SceneRenderer.h
    SceneRenderer.cpp
)
add_library(ofs::Render ALIAS OFS_Render)

target_include_directories(OFS_Render
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
    PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/stb"
)

target_link_libraries(OFS_Render
    PUBLIC
        ofs::Core
        ofs::Interfaces
        ofs_ext_glad
        glm::glm
)
