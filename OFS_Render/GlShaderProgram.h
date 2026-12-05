/***********************************************************************
 * OpenGL 4.5 GLSL 着色器程序封装 (GlShaderProgram)
 * 负责顶点/片元着色器编译、链接、错误日志输出与常用 Uniform 上传
 ***********************************************************************/

#pragma once

#include <glad/gl.h>
#include <glm/glm.hpp>
#include <string>

namespace ofs
{

class GlShaderProgram
{
public:
    GlShaderProgram() = default;
    ~GlShaderProgram();

    GlShaderProgram(const GlShaderProgram&) = delete;
    GlShaderProgram& operator=(const GlShaderProgram&) = delete;

    // 从源码编译并链接顶点与片元着色器
    bool compileFromSource(const char* pVertexSrc, const char* pFragmentSrc, std::string& outErrorLog);

    // 绑定当前着色器程序
    void bind() const;

    // 释放 GPU 程序句柄
    void destroy();

    // Uniform 上传接口
    void setMat4(const char* pName, const glm::mat4& mat) const;
    void setVec3(const char* pName, const glm::vec3& vec) const;
    void setFloat(const char* pName, float value) const;

    bool isValid() const;

private:
    GLuint compileStage(GLenum stageType, const char* pSrc, std::string& outErrorLog) const;

    // OpenGL Program 句柄
    GLuint mProgramId = 0;
};

} // namespace ofs
