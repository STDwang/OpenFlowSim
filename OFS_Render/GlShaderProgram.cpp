#include "GlShaderProgram.h"
#include <glm/gtc/type_ptr.hpp>

namespace ofs
{

GlShaderProgram::~GlShaderProgram()
{
    destroy();
}

void GlShaderProgram::destroy()
{
    if (mProgramId != 0)
    {
        glDeleteProgram(mProgramId);
        mProgramId = 0;
    }
}

GLuint GlShaderProgram::compileStage(GLenum stageType, const char* pSrc, std::string& outErrorLog) const
{
    GLuint shader = glCreateShader(stageType);
    glShaderSource(shader, 1, &pSrc, nullptr);
    glCompileShader(shader);

    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok)
    {
        GLint logLen = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &logLen);
        outErrorLog.resize(logLen > 1 ? static_cast<std::size_t>(logLen) : 1);
        glGetShaderInfoLog(shader, logLen, nullptr, outErrorLog.data());
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

bool GlShaderProgram::compileFromSource(const char* pVertexSrc, const char* pFragmentSrc, std::string& outErrorLog)
{
    destroy();
    GLuint vs = compileStage(GL_VERTEX_SHADER, pVertexSrc, outErrorLog);
    if (vs == 0)
    {
        return false;
    }
    GLuint fs = compileStage(GL_FRAGMENT_SHADER, pFragmentSrc, outErrorLog);
    if (fs == 0)
    {
        glDeleteShader(vs);
        return false;
    }

    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok)
    {
        GLint logLen = 0;
        glGetProgramiv(prog, GL_INFO_LOG_LENGTH, &logLen);
        outErrorLog.resize(logLen > 1 ? static_cast<std::size_t>(logLen) : 1);
        glGetProgramInfoLog(prog, logLen, nullptr, outErrorLog.data());
        glDeleteProgram(prog);
        return false;
    }

    mProgramId = prog;
    return true;
}

void GlShaderProgram::bind() const
{
    glUseProgram(mProgramId);
}

void GlShaderProgram::setMat4(const char* pName, const glm::mat4& mat) const
{
    const GLint loc = glGetUniformLocation(mProgramId, pName);
    if (loc >= 0)
    {
        glUniformMatrix4fv(loc, 1, GL_FALSE, glm::value_ptr(mat));
    }
}

void GlShaderProgram::setVec3(const char* pName, const glm::vec3& vec) const
{
    const GLint loc = glGetUniformLocation(mProgramId, pName);
    if (loc >= 0)
    {
        glUniform3fv(loc, 1, glm::value_ptr(vec));
    }
}

void GlShaderProgram::setFloat(const char* pName, float value) const
{
    const GLint loc = glGetUniformLocation(mProgramId, pName);
    if (loc >= 0)
    {
        glUniform1f(loc, value);
    }
}

bool GlShaderProgram::isValid() const
{
    return mProgramId != 0;
}

} // namespace ofs
