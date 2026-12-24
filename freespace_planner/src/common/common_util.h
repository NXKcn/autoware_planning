#ifndef COMMON_UTIL_H_
#define COMMON_UTIL_H_
#include <iostream>
#include <sstream>
#include <vector>
#include "acfw/rte/services/Logger.h"
namespace common {
#define GetElement(vec, index) GetEntity(vec, index, __LINE__, __FILE__)
template <typename T>
inline T &GetEntity(std::vector<T>* vec, int32_t index, int line = __LINE__, const char* file = __FILE__)
{
    try {
        return vec->at(index);
    }
    catch (std::exception& e) {
        InfoLog("e.what():%s", e.what());
        InfoLog("file:%s, line:%d", file, line);
        abort();
    };
};

template <typename T>
inline T &GetEntity(std::vector<T>& vec, int32_t index, int line = __LINE__, const char* file = __FILE__)
{
    try {
        return vec.at(index);
    }
    catch (std::exception& e) {
        InfoLog("e.what():%s", e.what());
        InfoLog("file:%s, line:%d", file, line);
        abort();
    };
};

#define GetLen(vec) GetVectorSize(vec, __LINE__, __FILE__)

template <typename T>
inline std::size_t GetVectorSize(const std::vector<T>* vec, int line = __LINE__, const char* file = __FILE__)
{
    try {
        return vec->size();
    }
    catch (std::exception& e) {
        InfoLog("e.what():%s", e.what());
        InfoLog("file:%s, line:%d", file, line);
        abort();
    }
};

template <typename T>
inline std::size_t GetVectorSize(std::vector<T>& vec, int line = __LINE__, const char* file = __FILE__)
{
    try {
        return vec.size();
    }
    catch (std::exception& e) {
        InfoLog("e.what():%s", e.what());
        InfoLog("file:%s, line:%d", file, line);
        abort();
    };
};

template <typename T>
std::string to_string_with_precision(const T a_value, const int n = 8)
{
    std::ostringstream out;
    out.precision(n);
    out << std::fixed << a_value;
    // out << std::setprecision(n) << a_value;
    return out.str();
}

} // namespace common

#endif // COMMON_UTIL_H
