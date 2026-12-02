#pragma once

#include <string>

namespace lamapf {
bool assert_failed(const std::string &message, const std::string &file, int line);
}// namespace lamapf

#ifdef NDEBUG
#define ASSERT(expr, msg) ((void) 0)
#else
#define ASSERT(expr, msg) \
    ((expr) ? (void) 0 : (void) ::lamapf::assert_failed((msg), __FILE__, __LINE__))
#endif

#define VERIFY(expr, msg) \
    ((expr) ? (void) 0 : (void) ::lamapf::assert_failed((msg), __FILE__, __LINE__))

#define FAILED_ASSERT(msg) ((void) ::lamapf::assert_failed((msg), __FILE__, __LINE__))
