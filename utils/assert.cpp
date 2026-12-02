#include <utils/assert.hpp>

#include <cstdlib>
#include <iostream>

namespace lamapf {
bool assert_failed(const std::string &message, const std::string &file, int line) {
    std::cout.flush();
    std::cerr << "\nassertion failed at " << file << ':' << line << '\n'
              << "  " << message << std::endl;
    std::abort();
    return true;
}
}// namespace lamapf
